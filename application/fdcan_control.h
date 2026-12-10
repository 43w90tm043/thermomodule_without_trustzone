#pragma once

#include "logging.h"

#include <cstdint>

namespace app
{

namespace msg
{
inline constexpr uint16_t temperature = 0x001;

// команды: хост -> модуль
inline constexpr uint16_t temp_start = 0x010;
inline constexpr uint16_t temp_stop  = 0x011;
inline constexpr uint16_t log_start  = 0x012;
inline constexpr uint16_t log_stop   = 0x013;
inline constexpr uint16_t log_get    = 0x014;

// ответы: модуль -> хост
inline constexpr uint16_t ack        = 0x015; // ack_packet
inline constexpr uint16_t log_header = 0x016; // uint32_t: число записей
inline constexpr uint16_t log_data   = 0x017; // log_record
} // namespace msg

struct ack_packet
{
    uint16_t command;
    uint16_t ok;
};

// Bus: template <class T> static bool send(uint16_t id, const T&) noexcept;
// send() возвращает false, если кадр не принят в TX FIFO.
template <class Bus, class Log>
class controller
{
public:
    explicit constexpr controller(Log& log) noexcept : log_{log} {}

    [[nodiscard]] bool on_command(uint32_t id) noexcept
    {
        bool ok = true;

        switch (id)
        {
        case msg::temp_start: stream_  = true;  break;
        case msg::temp_stop:  stream_  = false; break;
        case msg::log_start:
            dump_    = dump_state::idle; // стирание ломает идущую выгрузку
            ok       = log_.clear();
            logging_ = ok;
            break;
        case msg::log_stop:   logging_ = false; break;
        case msg::log_get:
            dump_total_ = log_.size();   // снимок: запись может продолжаться
            dump_pos_   = 0;
            dump_       = dump_state::header;
            break;
        default:
            return false;                // не наша команда
        }

        // потерянный ACK хост увидит по таймауту и повторит команду
        (void)Bus::send(msg::ack, ack_packet{static_cast<uint16_t>(id),
                                             static_cast<uint16_t>(ok)});
        return true;
    }

    void on_temperature(float celsius, uint32_t now_ms) noexcept
    {
        if (logging_ && !log_.append(now_ms, celsius))
        {
            logging_ = false;            // лог полон или ошибка flash
            (void)Bus::send(msg::ack, ack_packet{msg::log_start, 0U});
        }
        if (stream_) { (void)Bus::send(msg::temperature, celsius); }
    }

    // Неблокирующая выгрузка: вызывать из main loop.
    void poll() noexcept
    {
        if (dump_ == dump_state::header)
        {
            if (!Bus::send(msg::log_header, dump_total_)) { return; }
            dump_ = dump_state::data;
        }

        for (uint32_t i = 0; i < burst && dump_ == dump_state::data; ++i)
        {
            if (dump_pos_ >= dump_total_)
            {
                dump_ = dump_state::idle;
                break;
            }
            const auto r = log_.read(dump_pos_);
            if (!r)
            {
                dump_ = dump_state::idle; // хост увидит, что записей меньше
                break;
            }
            if (!Bus::send(msg::log_data, *r)) { break; } // FIFO занят
            ++dump_pos_;
        }
    }

    [[nodiscard]] bool busy() const noexcept { return dump_ != dump_state::idle; }

private:
    enum class dump_state : uint8_t { idle, header, data };

    static constexpr uint32_t burst = 8U;

    Log&       log_;
    bool       stream_     = false;
    bool       logging_    = false;
    dump_state dump_       = dump_state::idle;
    uint32_t   dump_pos_   = 0;
    uint32_t   dump_total_ = 0;
};

} // namespace app