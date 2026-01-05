#include "ec_sdo_api.h"
#include <ecrt.h> // IGH 头文件
#include <atomic>
#include <cstring>
#include <iostream>

namespace EcApi {

// ============================================================
// 内部实现类定义 (对外不可见)
// 这里存放所有的状态，保证多线程安全
// ============================================================
struct SdoImpl {
    struct ec_sdo_request *request = nullptr;

    enum class State { Idle, Busy, Success, Error };
    std::atomic<State> state{State::Idle};

    enum class Cmd { None, Read, Write };
    std::atomic<Cmd> cmd{Cmd::None};
    std::atomic<bool> new_cmd{false};

    uint8_t buffer[8]; // 数据缓存
    size_t data_size = 0;
};

// ============================================================
// SdoBase 实现
// ============================================================

// 构造函数：初始化共享状态
SdoBase::SdoBase() : impl_(std::make_shared<SdoImpl>()) {}

// 析构函数：默认处理 shared_ptr 引用计数
SdoBase::~SdoBase() = default;

void SdoBase::bind_handle(ec_sdo_request *req)
{
  if(impl_) impl_->request = req;
}

void SdoBase::request_read()
{
  if (!impl_) return;
  if (impl_->state == SdoImpl::State::Busy) return;
  
  impl_->cmd = SdoImpl::Cmd::Read;
  impl_->new_cmd = true;
}

void SdoBase::write_internal(const void *data, size_t size)
{
  if (!impl_) return;
  if (impl_->state == SdoImpl::State::Busy) return;

  // 写入缓存
  std::memcpy(impl_->buffer, data, size);
  impl_->data_size = size;
  
  impl_->cmd = SdoImpl::Cmd::Write;
  impl_->new_cmd = true;
}

void SdoBase::read_internal(void *data, size_t size) const
{
  if (!impl_) return;
  // 只有成功且有句柄时才拷贝
  if (impl_->request && impl_->state == SdoImpl::State::Success)
  {
    // 直接从 IGH 内存拷贝
    std::memcpy(data, ecrt_sdo_request_data(impl_->request), size);
  }
}

bool SdoBase::is_busy() const
{
  return impl_ && impl_->state == SdoImpl::State::Busy;
}
bool SdoBase::is_success() const
{
  return impl_ && impl_->state == SdoImpl::State::Success;
}
bool SdoBase::is_error() const
{
  return impl_ && impl_->state == SdoImpl::State::Error;
}

void SdoBase::update()
{
  if (!impl_ || !impl_->request) return;

  // 1. 获取底层 IGH 的最新状态
  ec_request_state_t ec_state = ecrt_sdo_request_state(impl_->request);

  // 2. 处理新指令 (主站线程处理)
  if (impl_->new_cmd)
  {
    impl_->new_cmd = false;
    impl_->state = SdoImpl::State::Busy;

    if (impl_->cmd == SdoImpl::Cmd::Read)
    {
      ecrt_sdo_request_read(impl_->request);
    }
    else if (impl_->cmd == SdoImpl::Cmd::Write)
    {
      std::memcpy(ecrt_sdo_request_data(impl_->request), impl_->buffer, impl_->data_size);
      ecrt_sdo_request_write(impl_->request);
    }
    return;
  }

  // 3. 更新状态机
  if (ec_state == EC_REQUEST_BUSY)
  {
    impl_->state = SdoImpl::State::Busy;
  }
  else if (ec_state == EC_REQUEST_SUCCESS)
  {
    impl_->state = SdoImpl::State::Success;
  }
  else if (ec_state == EC_REQUEST_ERROR)
  {
    impl_->state = SdoImpl::State::Error;
  }
}

} // namespace EcApi