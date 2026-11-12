#ifndef CASESTUDY_TOOLS_TEST_NODES_HPP
#define CASESTUDY_TOOLS_TEST_NODES_HPP

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <simple_timer/rt-sched.hpp>
#include <std_msgs/msg/int32.hpp>
#include <string>

#include "casestudy_tools/node_runtime_params.hpp"

// A node hosting one callback in an MC case study. Owns its own logger; the
// harness harvests logger.recorded_times after spin. Each instance gets its own
// MutuallyExclusive callback group so PreemptExecutor can dispatch them on
// independent SCHED_FIFO worker threads.
class CaseStudyNode {
public:
    node_time_logger logger;

    CaseStudyNode(std::string name, rclcpp::Node::SharedPtr node)
        : node_(std::move(node)), name_(std::move(name)) {
        srand(time(nullptr));
    }

    // Polymorphic so dynamic_pointer_cast<PublisherNode>/WorkerNode> works.
    virtual ~CaseStudyNode() = default;

    std::string get_name() const { return name_; }
    rclcpp::CallbackGroup::SharedPtr callback_group_;

    // Optional stochastic-execution-time generator. When nullptr, the callback
    // runs dummy_load(c_lo_ms) deterministically; when set, it runs
    // dummy_load(params->sample()).
    std::shared_ptr<NodeRuntimeParams> runtime_params = nullptr;

protected:
    rclcpp::Node::SharedPtr node_;
    std::string name_;
};

class PublisherNode : public CaseStudyNode {
public:
    PublisherNode(std::string name, std::string publish_topic, double c_lo_ms, int period_ms,
        int chain_id, rclcpp::Node::SharedPtr node,
        rclcpp::CallbackGroup::SharedPtr callback_group = nullptr);

    rclcpp::TimerBase::SharedPtr timer_;
    int count_max_ = 9999;
    int node_counter = 0;

    void setTimerPeriod(int period_ms, rclcpp::Node* node);

private:
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_;
    double c_lo_ms_;
    int period_ms_;
    int chain_id_;
    void timer_callback();
};

class WorkerNode : public CaseStudyNode {
public:
    WorkerNode(std::string name, std::string subscribe_topic, std::string publish_topic,
        double c_lo_ms, int period_ms, int chain_id, rclcpp::Node::SharedPtr node,
        rclcpp::CallbackGroup::SharedPtr callback_group = nullptr);

    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_;

private:
    double c_lo_ms_;
    int period_ms_;
    int chain_id_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_;
};

#endif  // CASESTUDY_TOOLS_TEST_NODES_HPP