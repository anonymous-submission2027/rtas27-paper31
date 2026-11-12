#include "casestudy_tools/test_nodes.hpp"

#include <rcl/timer.h>

#include <chrono>
#include <sstream>
#include <string>

#include "casestudy_tools/primes_workload.hpp"
#include "simple_timer/rt-sched.hpp"

rclcpp::QoS get_qos() {
    // KeepAll, matching the reference tree. Intra-process comms would defeat
    // measuring real cross-thread wakeup latency, so leave it off.
    return rclcpp::QoS(rclcpp::KeepAll());
}

double pick_runtime(CaseStudyNode* self, double c_lo_ms) {
    if (self->runtime_params) {
        return self->runtime_params->sample();
    }
    return c_lo_ms;
}

PublisherNode::PublisherNode(std::string name, std::string publish_topic, double c_lo_ms,
    int period_ms, int chain_id, rclcpp::Node::SharedPtr node,
    rclcpp::CallbackGroup::SharedPtr callback_group)
    : CaseStudyNode(std::move(name), std::move(node)),
      c_lo_ms_(c_lo_ms),
      period_ms_(period_ms),
      chain_id_(chain_id) {
    logger = create_logger();
    if (publish_topic.empty()) {
        publish_topic = name_;
    }
    pub_ = node_->create_publisher<std_msgs::msg::Int32>(publish_topic, get_qos());
    if (callback_group != nullptr) {
        callback_group_ = callback_group;
    } else {
        callback_group_ =
            node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    }
    timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(period_ms), [this]() { this->timer_callback(); },
        callback_group_);
}

void PublisherNode::timer_callback() {
    std::ostringstream ss;
    ss << "{\"operation\": \"start_work\", \"chain\": " << chain_id_ << ", \"node\": \"" << name_
       << "\", \"count\": " << node_counter;
    auto time_until_trigger = timer_->time_until_trigger();
    auto us = std::chrono::duration_cast<std::chrono::microseconds>(time_until_trigger);
    ss << ", \"next_release_us\": " << us.count() << "}";
    log_entry(logger, ss.str());

    double used = pick_runtime(this, c_lo_ms_);
    // a dropped job publishes nothing
    if (dummy_load(used)) {
        std_msgs::msg::Int32 msg;
        msg.data = node_counter;
        pub_->publish(msg);
    }

    ss.str("");
    ss << "{\"operation\": \"end_work\", \"chain\": " << chain_id_ << ", \"node\": \"" << name_
       << "\", \"count\": " << node_counter << ", \"target_runtime\": " << used << "}";
    log_entry(logger, ss.str());

    node_counter++;
    if (node_counter >= count_max_) {
        rclcpp::shutdown();
    }
}

WorkerNode::WorkerNode(std::string name, std::string subscribe_topic, std::string publish_topic,
    double c_lo_ms, int period_ms, int chain_id, rclcpp::Node::SharedPtr node,
    rclcpp::CallbackGroup::SharedPtr callback_group)
    : CaseStudyNode(std::move(name), std::move(node)),
      c_lo_ms_(c_lo_ms),
      period_ms_(period_ms),
      chain_id_(chain_id) {
    logger = create_logger();
    if (publish_topic.empty()) {
        publish_topic = name_;
    }
    auto callback = [this](const std_msgs::msg::Int32::SharedPtr msg) -> void {
        (void)msg;
        std::ostringstream ss;
        ss << "{\"operation\": \"start_work\", \"chain\": " << chain_id_ << ", \"node\": \""
           << name_ << "\", \"count\": " << msg->data << "}";
        log_entry(logger, ss.str());

        double used = pick_runtime(this, c_lo_ms_);
        // a dropped job publishes nothing
        if (dummy_load(used)) {
            auto new_msg = std_msgs::msg::Int32();
            new_msg.data = msg->data;
            pub_->publish(new_msg);
        }

        ss.str("");
        ss << "{\"operation\": \"end_work\", \"chain\": " << chain_id_ << ", \"node\": \"" << name_
           << "\", \"count\": " << msg->data << ", \"target_runtime\": " << used << "}";
        log_entry(logger, ss.str());
    };

    rclcpp::SubscriptionOptions sub_options;
    if (callback_group) {
        callback_group_ = callback_group;
    } else {
        callback_group_ =
            node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    }
    sub_options.callback_group = callback_group_;
    sub_ = node_->create_subscription<std_msgs::msg::Int32>(
        subscribe_topic, get_qos(), callback, sub_options);
    pub_ = node_->create_publisher<std_msgs::msg::Int32>(publish_topic, get_qos());
}