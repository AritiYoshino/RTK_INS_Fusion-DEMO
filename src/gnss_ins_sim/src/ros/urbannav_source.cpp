#include "urbannav_source.hpp"

#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <std_msgs/msg/string.hpp>

#include <stdexcept>
#include <utility>

namespace gnss_ins_sim::ros
{
namespace
{
std::string decode(const rosbag2_storage::SerializedBagMessage & record)
{
  rclcpp::Serialization<std_msgs::msg::String> serializer;
  rclcpp::SerializedMessage bytes(*record.serialized_data);
  std_msgs::msg::String message;
  serializer.deserialize_message(&bytes, &message);
  return message.data;
}
}  // namespace

GpsBaseEpochs UrbanNavSource::preload(const NodeConfig & config)
{
  GpsBaseEpochs base;
  if (config.fusion.mode != CouplingMode::tight || config.bag_path.empty()) {return base;}

  // Read the complete time-zero burst before advertising readiness. Decode
  // the base in a second pass so reader ordering cannot lose ephemerides.
  rosbag2_cpp::Reader reader;
  reader.open(config.bag_path);
  std::size_t expected = 0;
  for (const auto & topic : reader.get_metadata().topics_with_message_count) {
    if (topic.topic_metadata.name == config.ephemeris_topic) {expected = topic.message_count;}
  }
  if (!expected) {throw std::runtime_error("No broadcast ephemerides in " + config.bag_path);}
  rosbag2_storage::StorageFilter topics;
  topics.topics = {config.ephemeris_topic, config.rover_topic};
  reader.set_filter(topics);
  std::size_t received = 0;
  while (reader.has_next() && (received < expected || !gps_origin_s_)) {
    const auto record = reader.read_next();
    if (record->topic_name == config.ephemeris_topic) {
      ++received;
      add_ephemeris(decode(*record));
    } else if (!gps_origin_s_) {
      const auto first = parse_gps_observations(decode(*record), {});
      gps_origin_s_ = first.gps_time_s - first.bag_time_s.value_or(record->recv_timestamp * 1e-9);
    }
  }
  if (received != expected || ephemerides_.empty() || !gps_origin_s_) {
    throw std::runtime_error("Incomplete navigation data or missing " + config.rover_topic);
  }
  if (config.fusion.enabled && uses_rtk(config.fusion.model)) {
    rosbag2_cpp::Reader base_reader;
    base_reader.open(config.bag_path);
    topics.topics = {config.base_topic};
    base_reader.set_filter(topics);
    while (base_reader.has_next()) {
      auto epoch = parse_gps_observations(decode(*base_reader.read_next()), ephemerides_);
      base.try_emplace(epoch.gps_time_s, std::move(epoch));
    }
  }
  return base;
}

void UrbanNavSource::add_ephemeris(const std::string & json)
{
  for (const auto & eph : parse_gps_ephemerides(json)) {cache_gps_ephemeris(ephemerides_, eph);}
}

void UrbanNavSource::submit(const std::string & json, FusionEngine & engine)
{
  auto epoch = parse_gps_observations(json, ephemerides_);
  if (!gps_origin_s_) {
    // Legacy topic-only recordings have no bag clock. Anchor even if the
    // first observation has insufficient satellites to initialize.
    gps_origin_s_ = epoch.gps_time_s - epoch.bag_time_s.value_or(0.0);
  }
  const double time = epoch.bag_time_s.value_or(epoch.gps_time_s - *gps_origin_s_);
  engine.push_raw(time, std::move(epoch));
}
}  // namespace gnss_ins_sim::ros
