// SPDX-License-Identifier: Apache-2.0
#include "controller.hpp"
#include <csignal>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <sys/stat.h>
#include <zmq.h>

namespace d1 {
std::unique_ptr<Hardware> make_hardware(const Profile &profile);
#ifdef ACETELE_ROS2
void serve_ros(Controller &controller, const std::string &ns);
#endif

namespace {
volatile std::sig_atomic_t done = 0;
void cancel(int) { done = 1; }

void serve_ipc(Controller &controller, const std::string &address) {
    if (address.rfind("ipc:///", 0) != 0 || address.find('*') != std::string::npos)
        throw std::runtime_error("use a local absolute ipc:/// endpoint");
    std::signal(SIGINT, cancel);
    std::signal(SIGTERM, cancel);
    umask(0077);
    std::unique_ptr<void, decltype(&zmq_ctx_term)> ctx(zmq_ctx_new(), zmq_ctx_term);
    std::unique_ptr<void, decltype(&zmq_close)> socket(zmq_socket(ctx.get(), ZMQ_REP), zmq_close);
    int zero = 0, timeout = 5;
    int64_t size = 4096;
    if (!socket || zmq_setsockopt(socket.get(), ZMQ_LINGER, &zero, sizeof(zero)) ||
        zmq_setsockopt(socket.get(), ZMQ_RCVTIMEO, &timeout, sizeof(timeout)) ||
        zmq_setsockopt(socket.get(), ZMQ_SNDTIMEO, &timeout, sizeof(timeout)) ||
        zmq_setsockopt(socket.get(), ZMQ_MAXMSGSIZE, &size, sizeof(size)) ||
        zmq_bind(socket.get(), address.c_str()))
        throw std::runtime_error(zmq_strerror(zmq_errno()));
    char data[4096];
    while (!done) {
        const int n = zmq_recv(socket.get(), data, sizeof(data), 0);
        if (n < 0) {
            if (zmq_errno() != EAGAIN && zmq_errno() != EINTR)
                throw std::runtime_error(zmq_strerror(zmq_errno()));
            controller.tick(now_ns());
            continue;
        }
        if (n > static_cast<int>(sizeof(data)))
            throw std::runtime_error("oversize D1 request");
        const auto response = controller.handle({data, static_cast<size_t>(n)}, now_ns());
        if (zmq_send(socket.get(), response.data(), response.size(), 0) < 0)
            throw std::runtime_error(zmq_strerror(zmq_errno()));
    }
}
} // namespace
} // namespace d1

int main(int argc, char **argv) {
    try {
        if (argc < 3 || argc > 4)
            throw std::runtime_error("usage: acetele-d1t-controller PROFILE.json (--check | --ipc "
                                     "ipc:///PATH | --ros2 /NAMESPACE)");
        const std::string link = argv[2];
        std::ifstream file(argv[1]);
        if (!file)
            throw std::runtime_error("profile unavailable");
        const auto config = d1::parse({std::istreambuf_iterator<char>(file), {}});
        d1::Profile profile(config);
        if (link == "--check" && argc == 3) {
            std::cout << "Offline profile check passed for " << profile.model << " ("
                      << profile.axes.size() << " arm joints)\n";
            return 0;
        }
        if (argc != 4)
            throw std::runtime_error("missing controller endpoint");
        using Server = void (*)(d1::Controller &, const std::string &);
        Server serve = link == "--ipc" ? d1::serve_ipc : nullptr;
#ifdef ACETELE_ROS2
        if (link == "--ros2")
            serve = d1::serve_ros;
#endif
        if (!serve)
            throw std::runtime_error("controller transport unavailable");
        auto hw = d1::make_hardware(profile);
        d1::Controller controller(*hw, profile);
        try {
            serve(controller, argv[3]);
        } catch (...) {
            controller.shutdown();
            throw;
        }
        controller.shutdown();
    } catch (const std::exception &e) {
        std::cerr << "D1-T controller: " << e.what() << '\n';
        return 1;
    }
}
