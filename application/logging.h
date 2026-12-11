#pragma once

#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include "crc.h"  

namespace app
{

struct log_record
{
    uint32_t index;
    uint32_t time_ms;
    float    celsius;
    uint32_t check;
};
static_assert(sizeof(log_record) == 16);
template <class Flash, class Controller, uint32_t Base, uint32_t Size>
class flash_log
{
    static constexpr uint32_t sector_size = 4096U;
    static constexpr uint32_t rec_size    = sizeof(log_record);
    static constexpr uint32_t per_sector  = sector_size / rec_size;
    static constexpr uint32_t per_page    = 256U / rec_size;
    static constexpr uint32_t queue_size  = 16U;      // ~6 с при 2.5 SPS
    static constexpr uint32_t timeout_ms  = 1000U;

    static_assert(Base % sector_size == 0U);
    static_assert(Size != 0U && Size % sector_size == 0U);

public:
    static constexpr uint32_t capacity = Size / rec_size;
    enum class result : uint8_t { none, ok, failed };

    // Только при старте, до main loop: блокирующий поиск конца лога.
    [[nodiscard]] bool mount() noexcept
    {
        count_ = 0;
        while (count_ < capacity)
        {
            if (!ok(Flash::read(address(count_), std::span<uint8_t>{rx_})))
            {
                count_ = 0;
                return false;
            }
            for (uint32_t i = 0; i < per_page; ++i)
            {
                if (!valid(record_at(i), count_)) { return true; }
                ++count_;
            }
        }
        return true;
    }

    // Начать новый лог. Результат придёт через take_clear_result().
    void request_clear() noexcept
    {
        clear_pending_ = true;
        writable_      = false;
        q_head_ = q_count_ = 0;
        cancel_read();
        clear_result_ = result::none;
    }

    // Поставить запись в очередь. false: лог полон, неисправен или очередь занята.
    [[nodiscard]] bool append(uint32_t time_ms, float celsius) noexcept
    {
        const bool clearing = clear_pending_ || clearing_;
        if (!writable_ && !clearing) { return false; }
        if (q_count_ >= queue_size) { return false; }
        if (!clearing && count_ + q_count_ >= capacity) { return false; }

        queue_[(q_head_ + q_count_) % queue_size] = {time_ms, celsius};
        ++q_count_;
        return true;
    }

    // Запросить страницу, содержащую запись index.
    void request_page(uint32_t index) noexcept
    {
        page_first_  = index - index % per_page;
        read_wanted_ = true;
        page_ready_  = false;
        read_failed_ = false;
    }

    void cancel_read() noexcept { read_wanted_ = page_ready_ = read_failed_ = false; }

    [[nodiscard]] bool page_has(uint32_t index) const noexcept
    {
        return page_ready_ && index >= page_first_ && index - page_first_ < per_page;
    }

    [[nodiscard]] std::optional<log_record> record(uint32_t index) const noexcept
    {
        if (!page_has(index)) { return std::nullopt; }
        const log_record r = record_at(index - page_first_);
        if (!valid(r, index)) { return std::nullopt; }
        return r;
    }

    [[nodiscard]] bool read_pending() const noexcept { return read_wanted_; }
    [[nodiscard]] bool read_failed() const noexcept { return read_failed_; }

    void poll(uint32_t now_ms) noexcept
    {
        if (state_ != state::idle)
        {
            const result r = done_.exchange(result::none, std::memory_order_acquire);
            if (r == result::none)
            {
                if (now_ms - started_ms_ < timeout_ms) { return; }
                Controller::abort();
                fail();
            }
            else if (r == result::failed) { fail(); }
            else                          { advance(now_ms); }
        }
        if (state_ == state::idle) { start_next(now_ms); }
    }

    // true: засыпать нельзя, есть что обработать прямо сейчас.
    [[nodiscard]] bool needs_cpu() const noexcept
    {
        if (done_.load(std::memory_order_acquire) != result::none) { return true; }
        return state_ == state::idle &&
               (clear_pending_ || read_wanted_ || (writable_ && q_count_ != 0U));
    }

    [[nodiscard]] bool in_flight() const noexcept { return state_ != state::idle; }
    [[nodiscard]] uint32_t size() const noexcept { return clear_pending_ ? 0U : count_; }

    [[nodiscard]] result take_clear_result() noexcept { return take(clear_result_); }
    [[nodiscard]] bool take_fault() noexcept
    {
        const bool f = fault_;
        fault_ = false;
        return f;
    }

private:
    enum class state : uint8_t { idle, erase_wait, program_dma, program_wait, read_dma };

    struct sample { uint32_t time_ms; float celsius; };

    // IRQ context.
    static void on_done(bool success) noexcept
    {
        done_.store(success ? result::ok : result::failed, std::memory_order_release);
    }

    template <class E>
    [[nodiscard]] static bool ok(E e) noexcept { return e == E::ok; }

    // Flash/контроллер временно заняты: повторить на следующем poll().
    template <class E>
    [[nodiscard]] static bool retry(E e) noexcept
    {
        return e == E::controller_busy || e == E::device_busy;
    }

    [[nodiscard]] static constexpr uint32_t address(uint32_t index) noexcept
    {
        return Base + index * rec_size;
    }

    [[nodiscard]] static uint32_t checksum(const log_record& r) noexcept
    {
        const std::array<uint32_t, 3> words{
            r.index, r.time_ms, std::bit_cast<uint32_t>(r.celsius)};

        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        const uint32_t crc =
            stm32u3::crc::peripheral::calculate(std::span<const uint32_t>{words});
        __set_PRIMASK(primask);
        return crc;
    }

    [[nodiscard]] static bool valid(const log_record& r, uint32_t index) noexcept
    {
        return r.index == index && r.check == checksum(r);
    }

    [[nodiscard]] log_record record_at(uint32_t slot) const noexcept
    {
        log_record r{};
        std::memcpy(&r, &rx_[slot * rec_size], rec_size);
        return r;
    }

    [[nodiscard]] static result take(result& v) noexcept
    {
        const result r = v;
        v = result::none;
        return r;
    }

    void begin(state s, uint32_t now_ms) noexcept
    {
        state_      = s;
        started_ms_ = now_ms;
    }

    void wait_flash(state s, uint32_t now_ms) noexcept
    {
        begin(s, now_ms);
        done_.store(result::none, std::memory_order_relaxed);
        if (!ok(Flash::wait_ready_async(&on_done))) { fail(); }
    }

    void advance(uint32_t now_ms) noexcept
    {
        switch (state_)
        {
        case state::program_dma:
            wait_flash(state::program_wait, now_ms);
            return;

        case state::program_wait:
            if (!clear_pending_)        // иначе запись относится к старому логу
            {
                ++count_;
                q_head_ = (q_head_ + 1U) % queue_size;
                --q_count_;
            }
            break;

        case state::erase_wait:
            if (!clearing_) { erased_end_ += per_sector; }
            else
            {
                clearing_ = false;
                if (!clear_pending_)
                {
                    writable_     = true;
                    clear_result_ = result::ok;
                }
            }
            break;

        case state::read_dma:
            if (read_wanted_ && reading_first_ == page_first_)
            {
                read_wanted_ = false;
                page_ready_  = true;
            }
            break;

        case state::idle:
            break;
        }
        state_ = state::idle;
    }

    void fail() noexcept
    {
        if (state_ == state::read_dma)
        {
            read_wanted_ = false;
            read_failed_ = true;
        }
        else
        {
            if (clearing_ || clear_pending_) { clear_result_ = result::failed; }
            else                             { fault_ = true; }
            clearing_ = clear_pending_ = writable_ = false;
            q_head_ = q_count_ = 0;
        }
        state_ = state::idle;
    }

    // Приоритет: новый лог, стирание наперёд, запись, чтение.
    void start_next(uint32_t now_ms) noexcept
    {
        if (clear_pending_)
        {
            const auto e = Flash::erase_sector(Base, false);
            if (retry(e)) { return; }
            if (!ok(e))   { fail(); return; }

            clear_pending_ = false;
            clearing_      = true;
            count_         = 0;
            erased_end_    = per_sector;
            wait_flash(state::erase_wait, now_ms);
            return;
        }

        // Следующий сектор стирается, когда в текущем осталась половина.
        // Так за последней записью всегда есть стёртый слот (это нужно mount()).
        if (writable_ && erased_end_ < capacity && erased_end_ - count_ <= per_sector / 2U)
        {
            const auto e = Flash::erase_sector(address(erased_end_), false);
            if (retry(e)) { return; }
            if (!ok(e))   { fail(); return; }
            wait_flash(state::erase_wait, now_ms);
            return;
        }

        if (writable_ && q_count_ != 0U)
        {
            const sample& s = queue_[q_head_];
            log_record r{count_, s.time_ms, s.celsius, 0U};
            r.check = checksum(r);
            tx_ = std::bit_cast<std::array<uint8_t, rec_size>>(r);

            done_.store(result::none, std::memory_order_relaxed);
            begin(state::program_dma, now_ms);
            const auto e = Flash::program_page_async(
                address(count_), std::span<const uint8_t>{tx_}, &on_done);
            if (retry(e))    { state_ = state::idle; }
            else if (!ok(e)) { fail(); }
            return;
        }

        if (read_wanted_)
        {
            done_.store(result::none, std::memory_order_relaxed);
            begin(state::read_dma, now_ms);
            reading_first_ = page_first_;
            const auto e = Flash::read_async(
                address(page_first_), std::span<uint8_t>{rx_}, &on_done);
            if (retry(e))    { state_ = state::idle; }
            else if (!ok(e)) { fail(); }
        }
    }

    static constinit inline std::atomic<result> done_{result::none};

    // DMA-буферы: живут всё время операции
    alignas(4) std::array<uint8_t, rec_size> tx_{};
    alignas(4) std::array<uint8_t, 256>      rx_{};

    std::array<sample, queue_size> queue_{};
    uint32_t q_head_ = 0;
    uint32_t q_count_ = 0;

    uint32_t count_ = 0;
    uint32_t erased_end_ = 0;
    uint32_t page_first_ = 0;
    uint32_t reading_first_ = 0;
    uint32_t started_ms_ = 0;

    state  state_ = state::idle;
    result clear_result_ = result::none;
    bool clear_pending_ = false;
    bool clearing_ = false;
    bool writable_ = false;
    bool fault_ = false;
    bool read_wanted_ = false;
    bool page_ready_ = false;
    bool read_failed_ = false;
};

} // namespace app