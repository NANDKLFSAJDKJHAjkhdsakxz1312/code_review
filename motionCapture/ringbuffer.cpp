#include "ringbuffer.h"

// =========================================================================
// Ring Buffer 实现 (RT Safe)
// =========================================================================

SplineCoefficientsRingBuffer::SplineCoefficientsRingBuffer(int numJoints)
{
  preallocate(numJoints);
}

void SplineCoefficientsRingBuffer::preallocate(int numJoints)
{
  buffer.resize(BUFFER_SIZE);
  for (auto& item : buffer)
  {
    // 这里的 resize 会分配 vector 内存，但这只在启动时发生一次
    item.jointCoeffs.resize(numJoints);
    item.segmentDurations.reserve(10);  // 预留一些
  }
}

void SplineCoefficientsRingBuffer::clear()
{
  std::lock_guard<std::mutex> lock(mutex);
  readIndex         = 0;
  writeIndex        = 0;
  m_cancelRequested = false;
}

void SplineCoefficientsRingBuffer::cancel()
{
  {
    std::lock_guard<std::mutex> lock(mutex);
    m_cancelRequested = true;
  }
  cv_data.notify_all();
  cv_space.notify_all();
}


bool SplineCoefficientsRingBuffer::push_rt(BatchSplineCoefficients& coeffs)
{
  std::unique_lock<std::mutex> lock(mutex);

  // 等待空间 (Producer 不是 RT 关键路径，可以等待)
  cv_space.wait(lock, [this] {
    size_t nextWrite = (writeIndex + 1) % BUFFER_SIZE;
    return (nextWrite != readIndex) || m_cancelRequested;
  });

  if (m_cancelRequested) return false;

  // 【关键优化】原本是 copyFrom (深拷贝)，现在改为 swap。
  // 这意味着传入的 coeffs 会被掏空（变成 buffer 里旧的垃圾数据）。
  // 因为 coeffs 是 Producer 的局部临时变量 m_tempBatchCoeffs，
  // 它变成垃圾没关系，下次 Producer 会重新填充它。
  std::swap(buffer[writeIndex], coeffs);

  writeIndex = (writeIndex + 1) % BUFFER_SIZE;

  lock.unlock();
  cv_data.notify_one();
  return true;
}

bool SplineCoefficientsRingBuffer::try_pop_rt(BatchSplineCoefficients& target)
{
  std::unique_lock<std::mutex> lock(mutex);

  if (readIndex == writeIndex) return false;  // 真的空了

  // 极速交换，持有锁的时间极短
  std::swap(target, buffer[readIndex]);

  readIndex = (readIndex + 1) % BUFFER_SIZE;

  // lock 析构自动解锁
  cv_space.notify_one();
  return true;
}

bool SplineCoefficientsRingBuffer::isEmpty() const
{
  return readIndex == writeIndex;
}

bool SplineCoefficientsRingBuffer::isFull() const
{
  return ((writeIndex + 1) % BUFFER_SIZE) == readIndex;
}