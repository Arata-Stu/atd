#pragma once

#include <memory>
#include <stdexcept>

#include <rmw/rmw.h>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>

namespace atd_localization {
template<class T>
std::unique_ptr<T> read_sample(const rosbag2_storage::SerializedBagMessage & sample)
{
  // Deserialize directly from the stored CDR and transfer ownership to the typed publisher.
  auto message = std::make_unique<T>();
  if (rmw_deserialize(sample.serialized_data.get(),
    rosidl_typesupport_cpp::get_message_type_support_handle<T>(), message.get()) != RMW_RET_OK)
  {
    throw std::runtime_error("bag メッセージを復元できません: " + sample.topic_name);
  }
  return message;
}
}  // namespace atd_localization
