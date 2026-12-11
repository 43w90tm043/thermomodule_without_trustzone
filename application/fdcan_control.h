#pragma once

#include "logging.h"

#include <array>
#include <cstdint>
#include <optional>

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
inline constexpr uint16_t log_data   = 0x017; // log_chunk: 4 записи
} // namespace msg

// 64 байта: максимум CAN FD. Пустые места в последнем кадре заполнены нулями.
using log_chunk = std::array<log_record, 4>;
static_assert(sizeof(log_chunk) == 64);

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
        case msg::temp_stop:
            stream_      = false;
            temperature_ = std::nullopt;
            break;
        case msg::log_start:
            dump_ = dump_state::idle;    // старый лог сейчас будет стёрт
            log_.request_clear();
            logging_     = true;
            fault_ack_   = false;
            start_ack_   = std::nullopt;
            return true;                 // ACK после окончания стирания
        case msg::log_stop:   logging_ = false; break;
        case msg::log_get:
            log_.cancel_read();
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
        ++readings_;
        if (logging_ && !log_.append(now_ms, celsius))
        {
            logging_   = false;          // лог полон или очередь переполнена
            fault_ack_ = true;
        }
        if (stream_)
        {
            temperature_ = celsius;      // не ушло: повторим в poll()
            send_temperature();
        }
    }

    // Вызывать из main loop: двигает flash и выгрузку, ничего не ждёт.
    void poll(uint32_t now_ms) noexcept
    {
        log_.poll(now_ms);
        report_log_events();
        send_temperature();              // раньше кадров лога
        if (!temperature_) { send_dump(); }  // температура вперёд
        log_.poll(now_ms);               // сразу запустить запрошенное чтение
    }

    // true: засыпать нельзя. Место в TX FIFO ждём во сне (прерывание TFE).
    [[nodiscard]] bool needs_cpu() const noexcept { return log_.needs_cpu(); }

    // диагностика: измерений получено / кадров температуры принято в TX FIFO
    [[nodiscard]] uint32_t readings() const noexcept { return readings_; }
    [[nodiscard]] uint32_t sent() const noexcept { return sent_; }

    [[nodiscard]] bool busy() const noexcept { return dump_ != dump_state::idle; }

private:
    void report_log_events() noexcept
    {
        if (const auto r = log_.take_clear_result(); r != Log::result::none)
        {
            start_ack_ = (r == Log::result::ok);
            if (r == Log::result::failed) { logging_ = false; }
        }
        if (log_.take_fault() && logging_)
        {
            logging_   = false;
            fault_ack_ = true;
        }

        // отложенные ACK повторяются, пока не уйдут
        if (start_ack_ &&
            Bus::send(msg::ack, ack_packet{msg::log_start,
                                           static_cast<uint16_t>(*start_ack_)}))
        {
            start_ack_ = std::nullopt;
        }
        if (fault_ack_ && Bus::send(msg::ack, ack_packet{msg::log_start, 0U}))
        {
            fault_ack_ = false;
        }
    }

    // Хранится только последнее значение: устаревшая температура не нужна.
    void send_temperature() noexcept
    {
        if (temperature_ && Bus::send(msg::temperature, *temperature_))
        {
            temperature_ = std::nullopt;
            ++sent_;
        }
    }

    void send_dump() noexcept
    {
        if (dump_ == dump_state::header)
        {
            if (!Bus::send(msg::log_header, dump_total_)) { return; }
            dump_ = dump_state::data;
        }

        // заполняем TX FIFO, пока принимает
        while (dump_ == dump_state::data)
        {
            if (dump_pos_ >= dump_total_ || log_.read_failed())
            {
                dump_ = dump_state::idle;
                log_.cancel_read();
                return;
            }
            // страница (16 записей) кратна кадру (4 записи)
            if (!log_.page_has(dump_pos_))
            {
                if (!log_.read_pending()) { log_.request_page(dump_pos_); }
                return;
            }

            log_chunk chunk{};
            uint32_t n = 0;
            for (; n < chunk.size() && dump_pos_ + n < dump_total_; ++n)
            {
                const auto r = log_.record(dump_pos_ + n);
                if (!r)
                {
                    dump_ = dump_state::idle; // повреждённая запись
                    return;
                }
                chunk[n] = *r;
            }
            if (!Bus::send(msg::log_data, chunk)) { return; } // FIFO полон
            dump_pos_ += n;
        }
    }

    enum class dump_state : uint8_t { idle, header, data };


    Log&       log_;
    bool       stream_     = false;
    bool       logging_    = false;
    dump_state dump_       = dump_state::idle;
    std::optional<bool> start_ack_{};
    std::optional<float> temperature_{};
    uint32_t   readings_ = 0;
    uint32_t   sent_ = 0;
    bool       fault_ack_  = false;
    uint32_t   dump_pos_   = 0;
    uint32_t   dump_total_ = 0;
};

} // namespace app