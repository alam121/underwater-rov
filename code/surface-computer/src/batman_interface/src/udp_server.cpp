#include "batman_interface/udp_server.hpp"

#include <fmt/core.h>

#include <vector>
#include <string>
#include <mutex>
#include <thread>
#include <random>
#include <chrono>

namespace batman
{

    UDPServer::UDPServer(bool verbose)
        : verbose_{verbose}
    {
    }

    UDPServer::~UDPServer()
    {
        if (verbose_)
        {
            fmt::print("UDPServer shutting down...\n");
        }

        isRunning_ = false;
        if (recvThread_.joinable())
        {
            recvThread_.join();
        }

        close(socket_send_);
        close(socket_recv_);
    }

    void UDPServer::init()
    {
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_int_distribution<uint16_t> dis;
        init(1024, dis(gen), "", dis(gen), "");
    }

    void UDPServer::init(
        const uint32_t recvMaxSize,
        const uint16_t sendPort,
        const std::string_view sendAddr,
        const uint16_t recvPort,
        const std::string_view recvAddr)
    {
        // Reset everything if already initialized
        if (initialized_)
        {
            if (verbose_)
            {
                fmt::print("UDPServer already initialized. Resetting server...\n");
            }
            isRunning_ = false;
            recvThread_.join();

            close(socket_send_);
            close(socket_recv_);
        }
        else
        {
            if (verbose_)
            {
                fmt::print("UDPServer initializing...\n");
            }
        }

        sendPort_ = sendPort;
        sendAddr_ = sendAddr;
        recvPort_ = recvPort;
        recvAddr_ = recvAddr;

        std::unique_lock lck(recvMutex_);
        recvBuff_.resize(recvMaxSize);
        recvBuff_.shrink_to_fit();
        recvBuffTemp_.resize(recvMaxSize);
        recvBuffTemp_.shrink_to_fit();
        msgDataBuff_.resize(recvMaxSize);
        msgDataBuff_.shrink_to_fit();
        lck.unlock();

        // Creating socket for sending
        if (verbose_)
        {
            if (sendAddr_.empty())
            {
                fmt::print("Creating sending socket broadcasting on port: {}\n", sendPort_);
            }
            else
            {
                fmt::print("Creating sending socket for: {}:{}\n", sendAddr_, sendPort_);
            }
        }
        socket_send_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (socket_send_ < 0)
        {
            throw std::runtime_error(std::string("Send socket creation failed: ") + strerror(errno));
        }
        memset(&servaddr_send_, 0, sizeof(servaddr_send_));
        servaddr_send_.sin_family = AF_INET;
        servaddr_send_.sin_port = htons(sendPort_);
        if (sendAddr_.empty())
        {
            servaddr_send_.sin_addr.s_addr = INADDR_BROADCAST;
            int32_t enabled = 1;
            setsockopt(socket_send_, SOL_SOCKET, SO_BROADCAST, &enabled, sizeof(enabled));
        }
        else
        {
            servaddr_send_.sin_addr.s_addr = inet_addr(sendAddr_.c_str());
        }

        // Creating socket for receiving
        socket_recv_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (verbose_)
        {
            if (recvAddr_.empty())
            {
                fmt::print("Creating receiving socket for port: {}\n", recvPort_);
            }
            else
            {
                fmt::print("Creating receiving socket for: {}:{}\n", recvAddr_, recvPort_);
            }
        }
        if (socket_recv_ < 0)
        {
            throw std::runtime_error(std::string("Receive socket creation failed: ") + strerror(errno));
        }

        memset(&servaddr_recv_, 0, sizeof(servaddr_recv_));
        servaddr_recv_.sin_family = AF_INET;
        servaddr_recv_.sin_port = htons(recvPort_);
        servaddr_recv_.sin_addr.s_addr = INADDR_ANY;

        struct timeval tv{0, 100}; // 100 microseconds timeout for high-frequency data

        int32_t optval = 1;
        if (setsockopt(
                socket_recv_, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char *>(&tv),
                sizeof(struct timeval)) < 0)
        {
            throw std::runtime_error(
                std::string("Cannot set socket option SO_RCVTIMEO, error code: ") +
                strerror(errno));
        }
        if (setsockopt(socket_recv_, SOL_SOCKET, SO_REUSEPORT, &optval, sizeof(optval)) < 0)
        {
            throw std::runtime_error(
                std::string("Cannot set socket option SO_REUSEPORT, error code: ") +
                strerror(errno));
        }
        if (setsockopt(socket_recv_, SOL_SOCKET, SO_REUSEADDR, &optval, sizeof(optval)) < 0)
        {
            throw std::runtime_error(
                std::string("Cannot set socket option SO_REUSEADDR, error code: ") +
                strerror(errno));
        }
        if (bind(
                socket_recv_, reinterpret_cast<const struct sockaddr *>(&servaddr_recv_),
                sizeof(servaddr_recv_)) < 0)
        {
            throw std::runtime_error(
                std::string("Receive socket bind failed, error code: ") +
                strerror(errno));
        }

        isRunning_ = true;
        initialized_ = true;

        if (verbose_)
        {
            fmt::print("Starting receiving thread...\n");
        }

        recvThread_ = std::thread(
            [this]
            {
                udpReceiveThreadFun();
            });

        if (verbose_)
        {
            fmt::print("UDPServer initialized.\n");
        }
    }

    UDPServer::UDPMsg UDPServer::getMsg()
    {
        // Try to read from ring buffer first
        size_t readIdx = ringReadIdx_.load(std::memory_order_acquire);
        size_t writeIdx = ringWriteIdx_.load(std::memory_order_acquire);

        if (readIdx != writeIdx)
        {
            // Ring buffer has data
            auto &slot = ringBuffer_[readIdx % RING_BUFFER_SIZE];
            if (slot.valid.load(std::memory_order_acquire))
            {
                // Mark as invalid and return
                slot.valid.store(false, std::memory_order_release);
                ringReadIdx_.store(readIdx + 1, std::memory_order_release);
                return std::move(slot.msg);
            }
        }

        // Fall back to mutex-protected current message for compatibility
        std::lock_guard lck(recvMutex_);
        return currMsg_;
    }

    void UDPServer::sendMsg(const std::vector<uint8_t> &msg) const
    {
        const ssize_t res = sendto(
            socket_send_,
            msg.data(),
            msg.size(),
            MSG_DONTWAIT, reinterpret_cast<const struct sockaddr *>(&servaddr_send_),
            sizeof(servaddr_send_));
        if (res < 0 && verbose_)
        {
            fmt::print(stderr, "UDP send failed: {}\n", strerror(errno));
        }
        else if (verbose_)
        {
            fmt::print("UDP send {} bytes to {}:{}\n", res, inet_ntoa(servaddr_send_.sin_addr), ntohs(servaddr_send_.sin_port));
        }
    }

    void UDPServer::sendMsg(
        const std::vector<uint8_t> &msg,
        const uint16_t sendPort,
        const std::string &sendAddr) const
    {
        sockaddr_in servaddr_send{};
        memset(&servaddr_send, 0, sizeof(servaddr_send));
        servaddr_send.sin_family = AF_INET;
        servaddr_send.sin_port = htons(sendPort);
        if (sendAddr.empty())
        {
            servaddr_send.sin_addr.s_addr = INADDR_BROADCAST;
        }
        else
        {
            servaddr_send.sin_addr.s_addr = inet_addr(sendAddr.c_str());
        }

        sendto(
            socket_send_, msg.data(),
            msg.size(), MSG_DONTWAIT, (const struct sockaddr *)&servaddr_send, sizeof(servaddr_send));
        if (verbose_)
        {
            fmt::print("UDP send {} bytes to {}:{} (explicit)\n", msg.size(), sendAddr, sendPort);
        }
    }

    void UDPServer::udpReceiveThreadFun()
    {
        sockaddr_in servaddr_recv{};
        memset(&servaddr_recv, 0, sizeof(servaddr_recv));
        socklen_t len;

        bool recvFilter = true;
        if (recvAddr_.empty())
        {
            recvFilter = false;
        }

        while (isRunning_)
        {
            const auto n =
                recvfrom(
                    socket_recv_, recvBuffTemp_.data(), recvBuff_.size(), 0,
                    (struct sockaddr *)&servaddr_recv, &len);
            if (n > 0)
            {
                if (!recvFilter ||
                    (recvFilter && inet_addr(recvAddr_.c_str()) == servaddr_recv.sin_addr.s_addr))
                {
                    // Try to write to ring buffer first (lock-free)
                    size_t writeIdx = ringWriteIdx_.load(std::memory_order_acquire);
                    size_t readIdx = ringReadIdx_.load(std::memory_order_acquire);

                    if ((writeIdx - readIdx) < RING_BUFFER_SIZE)
                    {
                        // Ring buffer has space
                        auto &slot = ringBuffer_[writeIdx % RING_BUFFER_SIZE];
                        if (!slot.valid.load(std::memory_order_acquire))
                        {
                            // Prepare message data (copy from the temporary buffer that recvfrom filled)
                            msgDataBuff_.resize(n);
                            std::copy(recvBuffTemp_.begin(), recvBuffTemp_.begin() + n, msgDataBuff_.begin());

                            // Write to ring buffer slot
                            slot.msg.seq = seq_;
                            slot.msg.time = std::chrono::high_resolution_clock::now();
                            slot.msg.data = msgDataBuff_;
                            slot.valid.store(true, std::memory_order_release);
                            ringWriteIdx_.store(writeIdx + 1, std::memory_order_release);
                            seq_++;

                            // Notify callback if available
                            if (subscribed_)
                            {
                                cb_(slot.msg);
                            }
                            continue; // Skip the mutex-protected fallback
                        }
                    }

                    // Fall back to mutex-protected method if ring buffer is full
                    std::lock_guard lck(recvMutex_);
                    recvMsgSize_ = n;
                    seq_++;
                    // Store a copy of the freshly received data into recvBuff_
                    recvBuff_.assign(recvBuffTemp_.begin(), recvBuffTemp_.begin() + n);

                    // Use pre-allocated buffer to avoid repeated allocations
                    msgDataBuff_.resize(n);
                    std::copy(recvBuffTemp_.begin(), recvBuffTemp_.begin() + n, msgDataBuff_.begin());

                    currMsg_.seq = seq_;
                    currMsg_.time = std::chrono::high_resolution_clock::now();
                    currMsg_.data = msgDataBuff_;
                    if (subscribed_)
                    {
                        cb_(currMsg_);
                    }
                }
            }
        }
    }

} // namespace batman
