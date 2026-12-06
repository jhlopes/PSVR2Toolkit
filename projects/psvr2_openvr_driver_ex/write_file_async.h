#pragma once

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <algorithm>
#include <functional>
#include <vector>
#include <atomic>
#include <mutex>
#include <stack>

#include "util.h"

namespace psvr2_toolkit {
// A convenience wrapper class for performing asynchronous file writes on an existing handle.
class AsyncFileWriter {
public:
  // QueryPerformanceCounter in microseconds (same clock as GetHostTimestamp()).
  static uint64_t QpcMicros() {
    static LARGE_INTEGER frequency{};
    if (frequency.QuadPart == 0) {
      QueryPerformanceFrequency(&frequency);
    }
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    return static_cast<uint64_t>((static_cast<double>(now.QuadPart) / static_cast<double>(frequency.QuadPart)) * 1e6);
  }

private:
  // Structure to hold per-operation data.
  struct OverlappedWithData {
    OverlappedWithData(AsyncFileWriter *asyncWriter)
        : overlapped(), writerInstance(asyncWriter), hFile(NULL), hTimer(NULL), timeoutCallback(nullptr), startUs(0), timeoutUs(0), len(0) {
      hTimer = CreateWaitableTimerW(NULL, TRUE, NULL);

      if (hTimer == NULL) {
        // If we can't create a timer (should be very unlikely), abort.
        abort();
      }
    }

    OVERLAPPED overlapped;
    AsyncFileWriter *writerInstance;
    HANDLE hFile;
    HANDLE hTimer;
    std::function<void()> timeoutCallback;
    uint64_t startUs;   // QPC microseconds when the write was queued
    uint64_t timeoutUs; // timeout of this write
    // Private copy of the data: WriteFileEx may read the buffer after Write() returns (until completion), so the
    // caller's (stack) buffer must not be used.
    uint8_t data[96];
    DWORD len;
  };

  // A simple thread-safe object pool for OverlappedWithData structures.
  class OverlappedDataPool {
  private:
    std::stack<OverlappedWithData *> m_pool;
    std::mutex m_mutex;
    AsyncFileWriter *m_asyncWriter;

  public:
    OverlappedDataPool(AsyncFileWriter *asyncWriter, size_t initialSize) {
      m_asyncWriter = asyncWriter;

      for (size_t i = 0; i < initialSize; ++i) {
        m_pool.push(new OverlappedWithData(asyncWriter));
      }
    }

    ~OverlappedDataPool() {
      std::scoped_lock<std::mutex> lock(m_mutex);
      while (!m_pool.empty()) {
        delete m_pool.top();
        m_pool.pop();
      }
    }

    OverlappedWithData *Acquire() {
      std::scoped_lock<std::mutex> lock(m_mutex);
      if (m_pool.empty()) {
        // Pool is empty, allocate a new one on demand.
        return new OverlappedWithData(m_asyncWriter);
      } else {
        OverlappedWithData *ptr = m_pool.top();
        m_pool.pop();
        return ptr;
      }
    }

    void Release(OverlappedWithData *ptr) {
      std::scoped_lock<std::mutex> lock(m_mutex);
      m_pool.push(ptr);
    }
  };

public:
  AsyncFileWriter(size_t initialPoolSize = 16) : m_pool(this, initialPoolSize) {}

  ~AsyncFileWriter() {
    // Wait for all pending operations to finish or timeout before the object is destroyed.
    while (pendingOperations > 0) {
      SleepEx(100, TRUE); // Sleep in an alertable state to process callbacks.
    }
  }

  // Disable copy constructor and assignment operator.
  AsyncFileWriter(const AsyncFileWriter &) = delete;
  AsyncFileWriter &operator=(const AsyncFileWriter &) = delete;

  BOOL Write(HANDLE hFile, LPCVOID buffer, DWORD numberOfBytesToWrite, DWORD timeoutMilliseconds, std::function<void()> timeoutCallback) {
    if (numberOfBytesToWrite > sizeof(OverlappedWithData::data)) {
      SetLastError(ERROR_INVALID_PARAMETER);
      return FALSE;
    }

    // Acquire an OverlappedWithData structure from our pool.
    OverlappedWithData *opData = m_pool.Acquire();

    // It's crucial to zero out the overlapped structure before each use.
    ZeroMemory(&opData->overlapped, sizeof(OverlappedWithData::overlapped));

    opData->hFile = hFile; // Store the file handle
    opData->timeoutCallback = timeoutCallback;
    opData->startUs = QpcMicros();
    opData->timeoutUs = static_cast<uint64_t>(timeoutMilliseconds) * 1000;
    memcpy(opData->data, buffer, numberOfBytesToWrite);
    opData->len = numberOfBytesToWrite;

    pendingOperations++;
    {
      std::scoped_lock<std::mutex> lock(m_inFlightMutex);
      m_inFlight.push_back(opData);
    }

    if (!WriteFileEx(hFile, opData->data, numberOfBytesToWrite, &opData->overlapped, FileWriteCompletionRoutine)) {
      DWORD err = GetLastError();
      // If the write fails to queue, release the object back to the pool.
      RemoveInFlight(opData);
      m_pool.Release(opData);
      pendingOperations--;
      SetLastError(err);
      return FALSE;
    }

    LARGE_INTEGER dueTime;

    // Timeout is negative for a relative time. Units are in 100-nanosecond intervals.
    dueTime.QuadPart = -static_cast<LONGLONG>(timeoutMilliseconds) * 10000LL;

    if (!SetWaitableTimer(opData->hTimer, &dueTime, 0, TimerTimeoutRoutine, opData, FALSE)) {
      // If setting the timer fails, we must cancel the I/O we just queued
      CancelIoEx(hFile, &opData->overlapped);

      // The FileWriteCompletionRoutine will still run and handle cleanup.
      return FALSE;
    }

    return TRUE;
  }

  long GetPendingOperationCount() { return pendingOperations; }

  // Cancel only this writer's own in-flight writes (never other I/O on the handle, e.g. libpad's reads).
  // Returns how many cancels were issued.
  int CancelInFlight() {
    std::scoped_lock<std::mutex> lock(m_inFlightMutex);
    int n = 0;
    for (OverlappedWithData *op : m_inFlight) {
      if (CancelIoEx(op->hFile, &op->overlapped)) {
        n++;
      }
    }
    return n;
  }

  // Age (us) of the oldest write still in flight, 0 if none.
  uint64_t OldestInFlightAgeUs(uint64_t nowUs) {
    std::scoped_lock<std::mutex> lock(m_inFlightMutex);
    uint64_t age = 0;
    for (OverlappedWithData *op : m_inFlight) {
      if (nowUs > op->startUs) {
        age = std::max<uint64_t>(age, nowUs - op->startUs);
      }
    }
    return age;
  }

  // Called (on the writing thread, as an APC) when a write finishes: error code and how long it took (QPC us).
  std::function<void(DWORD, uint64_t)> completionCallback;

private:
  OverlappedDataPool m_pool;

  // Per writer: one controller's stalled writes must not block the other controller.
  std::atomic<long> pendingOperations = 0;

  std::mutex m_inFlightMutex;
  std::vector<OverlappedWithData *> m_inFlight;

  void RemoveInFlight(OverlappedWithData *op) {
    std::scoped_lock<std::mutex> lock(m_inFlightMutex);
    auto it = std::find(m_inFlight.begin(), m_inFlight.end(), op);
    if (it != m_inFlight.end()) {
      m_inFlight.erase(it);
    }
  }

  bool IsInFlight(OverlappedWithData *op) {
    std::scoped_lock<std::mutex> lock(m_inFlightMutex);
    return std::find(m_inFlight.begin(), m_inFlight.end(), op) != m_inFlight.end();
  }

  static VOID CALLBACK TimerTimeoutRoutine(LPVOID lpArgToCompletionRoutine, DWORD dwTimerLowValue, DWORD dwTimerHighValue) {
    OverlappedWithData *opData = static_cast<OverlappedWithData *>(lpArgToCompletionRoutine);

    // A timer APC can already be queued when the write completes (CancelWaitableTimer does not remove a queued APC),
    // and the pooled object may have been reused since. Ignore such stale timer APCs.
    AsyncFileWriter *writer = opData->writerInstance;
    if (writer && !writer->IsInFlight(opData)) {
      return;
    }
    if (QpcMicros() - opData->startUs + 2000 < opData->timeoutUs) {
      return;
    }

    // The timer has expired, so try to cancel this one I/O operation (never NULL: that would cancel every I/O
    // on the handle, including libpad's reads).
    // Note: The FileWriteCompletionRoutine will still be called, but with an error code.
    CancelIoEx(opData->hFile, &opData->overlapped);

    // Call the user-provided timeout callback if it exists.
    if (opData->timeoutCallback) {
      opData->timeoutCallback();
    }
  }

  static VOID CALLBACK FileWriteCompletionRoutine(DWORD dwErrorCode, DWORD dwNumberOfBytesTransfered, LPOVERLAPPED lpOverlapped) {
    OverlappedWithData *opData = reinterpret_cast<OverlappedWithData *>(lpOverlapped);

    if (opData->hTimer) {
      // We must cancel the timer in case the I/O completed *before* the timeout.
      // This prevents the TimerTimeoutRoutine from being called unnecessarily.
      CancelWaitableTimer(opData->hTimer);
    }

    AsyncFileWriter *writer = opData->writerInstance;
    uint64_t elapsedUs = QpcMicros() - opData->startUs;

    if (writer) {
      writer->RemoveInFlight(opData);
      if (writer->completionCallback) {
        writer->completionCallback(dwErrorCode, elapsedUs);
      }
      writer->m_pool.Release(opData);
      writer->pendingOperations--;
    }
  }
};
} // namespace psvr2_toolkit
