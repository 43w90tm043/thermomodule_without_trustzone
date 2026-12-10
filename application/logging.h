#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>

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

// Линейный лог на сырой NOR flash.
// Инвариант: за последней валидной записью всегда есть стёртый слот.
template <class Flash, uint32_t Base, uint32_t Size>
class flash_log
{
    static constexpr uint32_t sector_size = 4096U;
    static constexpr uint32_t rec_size    = sizeof(log_record);
    static constexpr uint32_t per_sector  = sector_size / rec_size;
    static constexpr uint32_t magic       = 0x544C4F47U;

    static_assert(Base % sector_size == 0U);
    static_assert(Size != 0U && Size % sector_size == 0U);

public:
    static constexpr uint32_t capacity = Size / rec_size;

    // Восстановить число записей после сброса.
    [[nodiscard]] bool mount() noexcept
    {
        alignas(4) std::array<uint8_t, 256> page{};
        count_ = 0;

        while (count_ < capacity)
        {
            if (!ok(Flash::read(address(count_), std::span<uint8_t>{page})))
            {
                count_ = 0;
                return false;
            }
            for (std::size_t off = 0; off < page.size(); off += rec_size)
            {
                log_record r{};
                std::memcpy(&r, &page[off], rec_size);
                if (!valid(r, count_)) { return true; }
                ++count_;
            }
        }
        return true;
    }

    // Начать новый лог (старый теряется).
    [[nodiscard]] bool clear() noexcept
    {
        count_ = 0;
        return ok(Flash::erase_sector(Base));
    }

    [[nodiscard]] bool append(uint32_t time_ms, float celsius) noexcept
    {
        if (count_ >= capacity) { return false; }

        // Следующий сектор стираем ДО записи последнего слота текущего.
        const uint32_t next = count_ + 1U;
        if (next < capacity && next % per_sector == 0U &&
            !ok(Flash::erase_sector(address(next))))
        {
            return false;
        }

        log_record r{count_, time_ms, celsius, 0U};
        r.check = checksum(r);
        const auto bytes = std::bit_cast<std::array<uint8_t, rec_size>>(r);

        if (!ok(Flash::program(address(count_), std::span<const uint8_t>{bytes})))
        {
            return false;
        }
        count_ = next;
        return true;
    }

    [[nodiscard]] std::optional<log_record> read(uint32_t index) const noexcept
    {
        if (index >= count_) { return std::nullopt; }

        alignas(4) std::array<uint8_t, rec_size> bytes{};
        if (!ok(Flash::read(address(index), std::span<uint8_t>{bytes})))
        {
            return std::nullopt;
        }

        const auto r = std::bit_cast<log_record>(bytes);
        if (!valid(r, index)) { return std::nullopt; }
        return r;
    }

    [[nodiscard]] uint32_t size() const noexcept { return count_; }

private:
    template <class E>
    [[nodiscard]] static bool ok(E e) noexcept { return e == E::ok; }

    [[nodiscard]] static constexpr uint32_t address(uint32_t index) noexcept
    {
        return Base + index * rec_size;
    }

    [[nodiscard]] static uint32_t checksum(const log_record& r) noexcept
    {
        return magic ^ r.index ^ r.time_ms ^ std::bit_cast<uint32_t>(r.celsius);
    }

    [[nodiscard]] static bool valid(const log_record& r, uint32_t index) noexcept
    {
        return r.index == index && r.check == checksum(r);
    }

    uint32_t count_ = 0;
};

} // namespace app