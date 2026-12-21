#include "binding_control/endpoint.hpp"
#include <stdexcept>
#include <iostream>
using namespace binding_control;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::to_string(__LINE__) + " " #x); } while(0)
int main() {
    double t=0;
    int writes=0, invalidations=0;
    bool connected=true, free=true, owner=true, write_ok=true;
    Signals s{false,false,false,false,true,true,true};
    auto endpoint = [&](std::string mode) {
        return Endpoint(mode, 88, 1.0, 4.0,
            [&](Signals& out){ if (!connected) return false; out=s; return true; },
            [&]{++writes; return write_ok;}, [&]{return free;}, [&]{return owner;}, [&]{return t;},
            [&]{ ++invalidations; free=true; });
    };
    auto observe=endpoint("observe");
    CHECK(!observe.request("observe",88,1,Operation::Start,false).empty() && !writes);
    auto server=endpoint("hardware");
    CHECK(!server.request("mock",88,1,Operation::Start,false).empty());
    CHECK(!server.request("hardware",87,1,Operation::Start,false).empty());
    CHECK(!server.request("hardware",88,1,Operation::Acknowledge,true).empty());
    auto start=[&](uint64_t id) {return server.request("hardware",88,id,Operation::Start,false);};
    free=false; CHECK(!start(1).empty());
    free=true; owner=false; CHECK(!start(1).empty());
    owner=true; connected=false; CHECK(!start(1).empty());
    connected=true;
    CHECK(writes==0 && !server.chassisClear());
    s[AtPoint]=false; CHECK(server.chassisClear());
    s[Fault]=true; CHECK(!server.chassisClear());
    s[Fault]=false; s[AtPoint]=true;
    CHECK(start(2).empty() && writes==1);
    CHECK(!server.chassisClear() && !start(3).empty());
    s[Busy]=true; server.poll();
    CHECK(server.cycle().phase()==Phase::Busy);
    owner=false; server.poll();
    CHECK(server.cycle().faulted() && !server.chassisClear());
    s[Busy]=false; owner=true;
    CHECK(!server.request("hardware",88,1,Operation::Acknowledge,true).empty());
    CHECK(server.request("hardware",88,2,Operation::Acknowledge,true).empty() && writes==1);
    CHECK(!start(2).empty() && start(3).empty() && writes==2);
    connected=false; server.poll(); connected=true; server.poll();
    CHECK(server.cycle().faulted() && !start(4).empty() && writes==2);
    auto one=endpoint("trigger_only");
    s.fill(false); writes=0;
    auto command=[&](uint64_t id, Operation op, bool confirmed) {
        return one.request("trigger_only",88,id,op,confirmed);
    };
    one.poll();
    CHECK(!one.ready() && !one.chassisClear());
    CHECK(!command(10,Operation::Start,true).empty() && !writes);
    CHECK(!command(0,Operation::Initialize,false).empty() && !writes);
    s[Trigger]=true;
    CHECK(!command(0,Operation::Initialize,true).empty());
    s[Trigger]=false;
    CHECK(command(0,Operation::Initialize,true).empty() && !writes);
    CHECK(one.ready() && one.chassisClear());
    // A timed PLC bit can rise and fall before polling resumes. A low sample
    // alone cannot prove the mechanism remained clear during the gap.
    connected=false; one.poll();
    CHECK(!one.valid() && one.needsCheck());
    connected=true; one.poll();
    CHECK(one.valid() && !one.ready() && !one.chassisClear());
    CHECK(!command(10,Operation::Start,true).empty() && !writes);
    CHECK(command(0,Operation::Initialize,true).empty());
    const auto before=invalidations;
    free=false; // a pending setpoint must be discarded on ownership loss
    owner=false; one.poll();
    CHECK(invalidations==before+1 && free);
    owner=true; one.poll();
    CHECK(one.needsCheck() && !one.ready() && !one.chassisClear());
    CHECK(command(0,Operation::Initialize,true).empty());
    CHECK(one.ready() && one.chassisClear() && !writes);
    CHECK(!command(10,Operation::Start,false).empty() && !writes);
    CHECK(!command(10,Operation::Confirm,true).empty() && !writes);
    s[Trigger]=true;
    CHECK(!command(10,Operation::Start,true).empty() && !writes);
    s[Trigger]=false;
    CHECK(command(10,Operation::Start,true).empty() && writes==1);
    CHECK(one.cycle().phase()==Phase::Unconfirmed && !one.chassisClear());
    CHECK(!command(0,Operation::Initialize,true).empty());
    t=1000;
    one.poll();
    CHECK(one.cycle().phase()==Phase::Unconfirmed && !one.ready());
    CHECK(!command(11,Operation::Start,true).empty() && writes==1);
    CHECK(!command(10,Operation::Confirm,false).empty());
    CHECK(!command(11,Operation::Confirm,true).empty());
    s[Trigger]=true;
    CHECK(!command(10,Operation::Confirm,true).empty());
    s[Trigger]=false;
    CHECK(command(10,Operation::Confirm,true).empty() && one.chassisClear());
    CHECK(one.cycle().phase()==Phase::OperatorConfirmed && writes==1);
    CHECK(!command(10,Operation::Start,true).empty());
    CHECK(command(11,Operation::Start,true).empty() && writes==2);
    one.lost(); one.poll();
    CHECK(one.cycle().faulted() && !one.chassisClear());
    CHECK(!command(0,Operation::Initialize,true).empty());
    CHECK(!command(11,Operation::Acknowledge,false).empty());
    CHECK(!command(10,Operation::Acknowledge,true).empty());
    CHECK(command(11,Operation::Acknowledge,true).empty());
    CHECK(one.needsCheck() && !one.chassisClear() && !one.ready());
    CHECK(!command(12,Operation::Start,true).empty());
    CHECK(command(0,Operation::Initialize,true).empty());
    CHECK(one.ready() && one.chassisClear() && writes==2);
    CHECK(!command(11,Operation::Start,true).empty());

    // Failure to receive a write acknowledgement must not leave a fresh
    // pre-write sample or an old initialization valid.
    write_ok=false;
    CHECK(!command(12,Operation::Start,true).empty() && writes==3);
    CHECK(one.cycle().faulted() && !one.valid());
    write_ok=true;
    CHECK(!command(0,Operation::Initialize,true).empty());
    CHECK(command(12,Operation::Acknowledge,true).empty());
    CHECK(one.needsCheck() && !one.chassisClear());
    CHECK(command(0,Operation::Initialize,true).empty());
    CHECK(!command(12,Operation::Start,true).empty() && writes==3);
    CHECK(command(13,Operation::Start,true).empty() && writes==4);
    std::cout<<"Binding endpoint tests passed\n";
}
