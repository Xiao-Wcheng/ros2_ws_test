#include "binding_control/server.hpp"
#include <set>

namespace bc = binding_control;

class MockNode final : public rclcpp::Node {
    std::string outcome_;
    int step_ = 0;
    bool one_bit_ = false;
    std::unique_ptr<bc::Server> server_;

    bool sample(bc::Signals& state) {
        if (one_bit_) {
            state.fill(false);
            if (step_ && step_++ < 4) state[bc::Trigger]=true;
            else step_=0;
            return true;
        }
        state = {false,false,false,false,true,true,true};
        if (!step_) return true;
        const int i = step_++;
        if (i == 1) state[bc::Trigger]=true;
        if (i >= 2 && i <= 6) state[bc::Busy]=true;
        if (i == 4) {
            if (outcome_=="fault") state[bc::Fault]=true;
            if (outcome_=="disconnect") return false;
            if (outcome_=="interlock") state[bc::Standstill]=false;
        }
        if (i >= 7 && i < 10 && outcome_=="success") state[bc::Done]=true;
        if (i >= 10) step_=0;
        return true;
    }
public:
    MockNode():Node("binding_mock") {
        outcome_=declare_parameter<std::string>("outcome","success");
        const std::set<std::string> valid{"success","timeout","fault","disconnect","interlock"};
        if (!valid.count(outcome_)) throw std::invalid_argument("Invalid mock outcome");
        one_bit_=declare_parameter<bool>("trigger_only",true);
        if (one_bit_ && outcome_!="success")
            throw std::invalid_argument("Fault scenarios require trigger_only:=false");
        server_=std::make_unique<bc::Server>(*this,one_bit_ ? "mock_trigger_only" : "mock",50,0.5,1.5,
            [this](bc::Signals& s){return sample(s);},
            [this]{step_=1;return true;}, []{return true;}, []{return true;});
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc,argv);
    try { rclcpp::spin(std::make_shared<MockNode>()); }
    catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("binding_mock"),"%s",e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
