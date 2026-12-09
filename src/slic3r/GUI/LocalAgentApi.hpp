#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <nlohmann/json_fwd.hpp>

namespace Slic3r::GUI {

// Default loopback port when ORCA_AGENT_API_PORT is unset. 13618 is the OAuth callback server and 13619 the
// MCP endpoint (Mcp::kDefaultPort); sharing either would let whichever starts second fail to bind.
inline constexpr unsigned kLocalAgentApiDefaultPort = 13620;

// Opt-in, authenticated loopback transport. Handler runs on the IO thread;
// dispatch GUI work with CallAfter. Reply is safe to retain across shutdown.
class LocalAgentApi
{
public:
    using Reply = std::function<void(int, const nlohmann::json &)>;
    using Handler = std::function<void(const std::string &, const std::string &, Reply)>;

    LocalAgentApi() = default;
    ~LocalAgentApi();
    LocalAgentApi(const LocalAgentApi &) = delete;
    LocalAgentApi &operator=(const LocalAgentApi &) = delete;

    bool start(Handler handler);
    void stop();

private:
    struct State;
    std::mutex             m_mutex;
    std::shared_ptr<State> m_state;
    std::thread            m_thread;
};

} // namespace Slic3r::GUI
