#include "stm32u3xx.h"
#include "clock.h"
#include "gpio.h"
#include "swo.h"
#include "rng.h"
#include "rtc.h"
#include "wdg.h"
#include "crc.h"
#include "spilite.h"
#include "ads1262.h"
#include "thermo.h"   
#include "octospi.h"
#include "w25q512jvfim.h"
#include "file_system.h"
#include "fdcan.h"
#include "fdcan_protocol.h"
#include "fdcan_control.h"
#include "arm_math.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

using namespace stm32u3;

namespace cfg
{
inline constexpr gpio::pin_config out_high{
    .mode = gpio::mode::output, .speed = gpio::speed::high};

inline constexpr gpio::pin_config out_very_high{
    .mode = gpio::mode::output, .speed = gpio::speed::very_high};

inline constexpr gpio::pin_config fdcan_af{
    .mode = gpio::mode::af, .speed = gpio::speed::high, .af = 9};

inline constexpr gpio::pin_config spi_af{
    .mode = gpio::mode::af, .speed = gpio::speed::very_high, .af = 5};

inline constexpr gpio::pin_config spi_af_pullup{
    .mode = gpio::mode::af, .speed = gpio::speed::very_high,
    .pull = gpio::pull::up, .af = 5};
} // namespace cfg

namespace
{
constexpr uint8_t  k_local_node          = 1;
constexpr uint32_t k_adc_setup_attempts  = 3;
constexpr uint32_t k_hcan_tick_period_ms = 1000;
constexpr bool     k_run_flash_test      = false; // тест стирает сектор и включает memory-mapped

template <class T, std::size_t N>
class spsc_queue
{
    static_assert(std::has_single_bit(N), "N must be a power of two");
    static_assert(std::atomic<uint32_t>::is_always_lock_free);

public:
    [[nodiscard]] bool push(const T& v) noexcept // producer (ISR)
    {
        const uint32_t h = head_.load(std::memory_order_relaxed);
        const uint32_t t = tail_.load(std::memory_order_acquire);
        if (h - t >= N) { return false; }

        buf_[h & mask] = v;
        head_.store(h + 1U, std::memory_order_release);
        return true;
    }

    [[nodiscard]] std::optional<T> pop() noexcept // consumer (main loop)
    {
        const uint32_t t = tail_.load(std::memory_order_relaxed);
        const uint32_t h = head_.load(std::memory_order_acquire);
        if (t == h) { return std::nullopt; }

        const T v = buf_[t & mask];
        tail_.store(t + 1U, std::memory_order_release);
        return v;
    }

private:
    static constexpr uint32_t mask = static_cast<uint32_t>(N - 1U);

    std::array<T, N>      buf_{};
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
};

} // namespace

// ============================================================================
//  Flash W25Q512JV (OCTOSPI1 + GPDMA)
// ============================================================================
namespace w25q = qspi::w25q512jv;

using flash_rx_dma = gpdma::channel<9>;
using flash_tx_dma = gpdma::channel<10>;

constexpr uint32_t octospi1_gpdma_req = 40U;

using flash_controller = qspi::controller<
    OCTOSPI1_BASE,
    OCTOSPI1_IRQn,
    w25q::device_traits,
    flash_rx_dma,
    flash_tx_dma,
    octospi1_gpdma_req,
    octospi1_gpdma_req>;

using flash = w25q::driver<flash_controller>;

// ----------------------------------------------------------------------------
//  Flash test: async (GPDMA + IRQ) program/read + memory-mapped
// ----------------------------------------------------------------------------
namespace
{
// ВНИМАНИЕ: сектор по этому адресу СТИРАЕТСЯ тестом (последний 4 KiB сектор).
constexpr uint32_t    k_flash_test_addr = 0x03FFF000UL;
constexpr std::size_t k_flash_test_size = 4U * w25q::page_size_bytes; // 1 KiB

alignas(4) std::array<uint8_t, k_flash_test_size> g_flash_tx{};
alignas(4) std::array<uint8_t, k_flash_test_size> g_flash_rx{};

constinit std::atomic<bool> g_flash_done{false};
constinit std::atomic<bool> g_flash_ok{false};

bool g_flash_pattern_valid = false;

enum class dma_wait : uint8_t { done, failed, timeout };
} // namespace

// Вызывается из IRQ.
static void on_flash_done(bool ok) noexcept
{
    g_flash_ok.store(ok, std::memory_order_relaxed);
    g_flash_done.store(true, std::memory_order_release);
}

[[nodiscard]] static dma_wait wait_flash_dma(uint32_t timeout_ms)
{
    const auto start = static_cast<uint32_t>(clock::millis().count());

    while (!g_flash_done.load(std::memory_order_acquire))
    {
        const auto now = static_cast<uint32_t>(clock::millis().count());
        if (now - start >= timeout_ms) { return dma_wait::timeout; }
    }
    return g_flash_ok.load(std::memory_order_relaxed) ? dma_wait::done
                                                      : dma_wait::failed;
}

[[nodiscard]] static bool flash_step(w25q::error e, uint32_t step)
{
    if (e == w25q::error::ok) { return true; }

    swo::out << "flash async: step " << step
             << " failed, err=" << static_cast<uint32_t>(e) << "\r\n";
    return false;
}

static void dump_flash_dma_state(uint32_t step)
{
    auto* tx = flash_tx_dma::regs();
    auto* rx = flash_rx_dma::regs();

    swo::out << "dbg step=" << step
             << " irq_cnt=" << flash_controller::irq_count()
             << " busy="    << static_cast<uint32_t>(flash_controller::busy())
             << "\r\n"
             << "  OSPI SR=" << swo::hex(OCTOSPI1->SR)
             << " CR="  << swo::hex(OCTOSPI1->CR)
             << " DLR=" << swo::hex(OCTOSPI1->DLR)
             << " nvic_en=" << NVIC_GetEnableIRQ(OCTOSPI1_IRQn)
             << " pend="    << NVIC_GetPendingIRQ(OCTOSPI1_IRQn)
             << "\r\n"
             << "  TX CCR=" << swo::hex(tx->CCR)
             << " CSR="  << swo::hex(tx->CSR)
             << " CTR2=" << swo::hex(tx->CTR2)
             << " BNDT=" << swo::hex(tx->CBR1 & 0xFFFFU)
             << " SAR="  << swo::hex(tx->CSAR)
             << " DAR="  << swo::hex(tx->CDAR)
             << "\r\n"
             << "  RX CCR=" << swo::hex(rx->CCR)
             << " CSR=" << swo::hex(rx->CSR)
             << "\r\n";
}

[[nodiscard]] static bool flash_dma_step(uint32_t step, uint32_t timeout_ms)
{
    const auto r = wait_flash_dma(timeout_ms);
    if (r == dma_wait::done) { return true; }

    swo::out << "flash async: step " << step
             << (r == dma_wait::timeout ? " dma timeout" : " dma error")
             << "\r\n";

    dump_flash_dma_state(step);   // до abort(), иначе состояние потеряется
    flash_controller::abort();    // освобождаем контроллер для следующих шагов
    return false;
}

template <w25q::program_mode PM, w25q::read_mode RM>
[[nodiscard]] static bool test_flash_async()
{
    constexpr uint32_t page = w25q::page_size_bytes;

    swo::out << "flash async test: program_mode=" << static_cast<uint32_t>(PM)
             << " read_mode=" << static_cast<uint32_t>(RM) << "\r\n";

    for (std::size_t i = 0; i < g_flash_tx.size(); ++i)
    {
        g_flash_tx[i] = static_cast<uint8_t>((i * 7U + 0x5AU) ^ (i >> 8));
    }

    // 1. Стирание (блокирующее)
    if (!flash_step(flash::erase_sector(k_flash_test_addr), 1)) { return false; }

    // 2. Async program постранично
    for (uint32_t off = 0; off < k_flash_test_size; off += page)
    {
        g_flash_done.store(false, std::memory_order_release);

        if (!flash_step(flash::program_page_async<PM>(
                k_flash_test_addr + off,
                std::span<const uint8_t>{g_flash_tx.data() + off, page},
                on_flash_done), 2))
        {
            return false;
        }

        if (!flash_dma_step(2, 100)) { return false; }
        if (!flash_step(flash::wait_ready(), 3)) { return false; }
    }

    // 3. Async read всего буфера
    g_flash_rx.fill(0xA5);
    g_flash_done.store(false, std::memory_order_release);

    if (!flash_step(flash::read_async<RM>(
            k_flash_test_addr,
            std::span<uint8_t>{g_flash_rx},
            on_flash_done), 4))
    {
        return false;
    }

    if (!flash_dma_step(4, 100)) { return false; }

    // 4. Сравнение
    const auto [it_tx, it_rx] = std::mismatch(g_flash_tx.begin(), g_flash_tx.end(),
                                              g_flash_rx.begin());
    if (it_tx != g_flash_tx.end())
    {
        const auto idx = static_cast<uint32_t>(it_tx - g_flash_tx.begin());
        swo::out << "flash async: MISMATCH at +" << idx
                 << " exp=" << swo::hex(static_cast<uint32_t>(*it_tx))
                 << " got=" << swo::hex(static_cast<uint32_t>(*it_rx)) << "\r\n";
        flash_controller::abort();
        return false;
    }

    swo::out << "flash async: OK (" << static_cast<uint32_t>(k_flash_test_size)
             << " bytes)\r\n";
    return true;
}

static void test_memory_mapped_addresses()
{
    if (const auto e = flash::enable_memory_mapped(); e != w25q::error::ok)
    {
        swo::out << "flash memory-mapped failed, err="
                 << static_cast<uint32_t>(e) << "\r\n";
        return;
    }

    const auto map = flash::memory_map();

    if (g_flash_pattern_valid && k_flash_test_addr + k_flash_test_size <= map.size())
    {
        uint32_t bad = 0;
        for (std::size_t i = 0; i < k_flash_test_size; ++i)
        {
            if (map[k_flash_test_addr + i] != g_flash_tx[i]) { ++bad; }
        }
        swo::out << "MM vs async-written pattern: mismatches=" << bad << "\r\n";
    }

    constexpr std::array<uint32_t, 5> addresses{
        0x00000000UL, 0x00100000UL, 0x01000000UL, 0x02000000UL, 0x03FFFFFCUL};

    for (const uint32_t address : addresses)
    {
        if (address >= map.size()) { continue; }

        const uint8_t value = map[address];

        swo::out << "MM[" << swo::hex(address) << "] = "
                 << swo::hex(static_cast<uint32_t>(value)) << "\r\n";
    }
}

template <w25q::read_mode RM>
[[nodiscard]] static bool test_flash_read_lengths()
{
    constexpr std::array<std::size_t, 10> lens{1, 2, 3, 5, 15, 16, 17, 255, 1000, 1021};

    for (const std::size_t len : lens)
    {
        const std::size_t off = len % 5U;                  // невыровненный адрес флеша
        if (off + len > k_flash_test_size) { continue; }

        g_flash_rx.fill(0xA5);
        g_flash_done.store(false, std::memory_order_release);

        if (!flash_step(flash::read_async<RM>(
                k_flash_test_addr + static_cast<uint32_t>(off),
                std::span<uint8_t>{g_flash_rx.data(), len},
                on_flash_done), 5))
        {
            return false;
        }
        if (!flash_dma_step(5, 100)) { return false; }

        const bool data_ok = std::equal(g_flash_rx.begin(),
                                        g_flash_rx.begin() + static_cast<std::ptrdiff_t>(len),
                                        g_flash_tx.begin() + static_cast<std::ptrdiff_t>(off));
        const bool tail_ok = (g_flash_rx[len] == 0xA5);    // за границей буфера не писали

        if (!data_ok || !tail_ok)
        {
            swo::out << "flash read len=" << static_cast<uint32_t>(len)
                     << " off=" << static_cast<uint32_t>(off)
                     << " FAIL data=" << static_cast<uint32_t>(data_ok)
                     << " tail=" << static_cast<uint32_t>(tail_ok) << "\r\n";
            return false;
        }
    }

    swo::out << "flash read lengths: OK (rm=" << static_cast<uint32_t>(RM) << ")\r\n";
    return true;
}

static void test_flash()
{

    // Async-тесты идут ПЕРВЫМИ: потом контроллер переходит в memory-mapped.
    const bool a = test_flash_async<w25q::program_mode::single, w25q::read_mode::quad_output>();
    const bool b = test_flash_async<w25q::program_mode::quad,   w25q::read_mode::quad_io>();

        const bool c = test_flash_read_lengths<w25q::read_mode::quad_output>() &&
                   test_flash_read_lengths<w25q::read_mode::quad_io>();

    g_flash_pattern_valid = a && b && c;

    if (g_flash_pattern_valid) { swo::out << "flash async test: PASS\r\n"; }
    else                       { swo::out << "flash async test: FAIL\r\n"; }

    test_memory_mapped_addresses();
}

// ============================================================================
//  CAN FD
// ============================================================================
using fdcan_tx   = gpio::pin<gpio::port_a, 12, cfg::fdcan_af>;
using fdcan_rx   = gpio::pin<gpio::port_a, 11, cfg::fdcan_af>;
using fdcan_stb  = gpio::pin<gpio::port_a, 10, cfg::out_high>;
using fdcan_gpio = gpio::pin<gpio::port_a,  9, cfg::out_high>;

static void fdcan_pins_init()
{
    fdcan_tx::init();
    fdcan_rx::init();
    fdcan_stb::init();
    fdcan_stb::reset();   // transceiver out of standby
    fdcan_gpio::init();
}

[[nodiscard]] static hcan::CanFdFrame to_hcan(const fdcan::Frame& msg)
{
    hcan::CanFdFrame frame{};
    frame.id     = msg.id;
    frame.length = msg.length;
    std::copy_n(msg.data.data(), msg.length, &frame.data[0]);
    return frame;
}

[[nodiscard]] static std::optional<fdcan::Frame> to_fdcan(const hcan::CanFdFrame& frame)
{
    return fdcan::make_frame(
        frame.id,
        std::span<const uint8_t>{&frame.data[0], static_cast<std::size_t>(frame.length)},
        fdcan::BitRateSwitch::On);
}

using HcanProtocol = hcan::Protocol<4096, 1>;

static HcanProtocol g_hcan{k_local_node};

// ----------------------------------------------------------------------------
//  Управление: старт/стоп температуры и логгирования, выгрузка лога
// ----------------------------------------------------------------------------
struct can_bus
{
    // false = кадр не принят (например, TX FIFO занят)
    template <class T>
    [[nodiscard]] static bool send(uint16_t id, const T& value) noexcept
    {
        hcan::CanFdFrame frame{};

        const auto result = hcan::Tx::make_publish(
            4,
            id,
            k_local_node,
            hcan::Config::BroadcastNode,
            hcan::to_bytes(value),
            frame);

        if (result != hcan::Result::Ok) { return false; }

        const auto tx = to_fdcan(frame);
        return tx && fdcan::Fdcan1::send(*tx) == fdcan::Error::Ok;
    }
};

// 4 MiB, ~29 часов при 2.5 SPS. Область не должна использоваться файловой системой.
using temperature_log = app::flash_log<flash, flash_controller, 0x02000000UL, 0x00400000UL>;

static temperature_log                              g_log;
static app::controller<can_bus, temperature_log>    g_control{g_log};

static void print_can_frame(const fdcan::Frame& msg)
{
    swo::out << "CAN RX: ID=0x" << swo::hex(msg.id)
             << " DLC=0x" << swo::hex(static_cast<uint32_t>(msg.length))
             << " DATA=";

    for (const uint8_t b : msg.payload())
    {
        swo::out << swo::hex(static_cast<uint32_t>(b)) << " ";
    }
    swo::out << "\r\n";
}

static void handle_hcan_event(const HcanProtocol::Event& event)
{
    using Type = HcanProtocol::Event::Type;

    switch (event.type)
    {
    case Type::Publish:
        swo::out << "hcan publish, id=" << swo::hex(event.id.message_id) << "\r\n";
        break;
    case Type::Request:
        swo::out << "hcan request\r\n";
        break;
    case Type::Response:
        swo::out << "hcan response\r\n";
        break;
    case Type::TransferComplete:
        swo::out << "hcan transfer complete, size="
                 << static_cast<uint32_t>(event.payload.size()) << "\r\n";
        break;
    case Type::Error:
        swo::out << "hcan error: " << static_cast<uint32_t>(event.error) << "\r\n";
        break;
    case Type::None:
    default:
        break;
    }
}


// Разбор команды прямо из 29-битного ID: message 23..14, destination 6..0.
[[nodiscard]] static bool handle_command(uint32_t can_id)
{
    const uint32_t destination = can_id & 0x7FU;
    const uint32_t message     = (can_id >> 14) & 0x3FFU;

    if (destination != k_local_node || !g_control.on_command(message))
    {
        return false;
    }
    swo::out << "command " << swo::hex(message) << "\r\n";
    return true;
}

static void service_can()
{
    const auto events = fdcan::Fdcan1::take_events();

    if (events != fdcan::BusEvent::None)
    {
        swo::out << "CAN events="
                 << swo::hex(fdcan::to_underlying(events))
                 << "\r\n";

        if (fdcan::has(events, fdcan::BusEvent::BusOff))
        {
            fdcan::Fdcan1::restart_after_bus_off();
        }
    }


constexpr uint32_t k_max_can_frames_per_iteration = 8U;

for (uint32_t i = 0; i < k_max_can_frames_per_iteration; ++i)
{
    const auto rx = fdcan::Fdcan1::receive();

    if (!rx)
    {
        break;
    }

    print_can_frame(*rx);

    if (handle_command(rx->id))
    {
        continue;
    }

    const auto event = g_hcan.receive(
        to_hcan(*rx),
        clock::millis().count());

    handle_hcan_event(event);
}
}

// ============================================================================
//  ADS1262 + PT1000
// ============================================================================

using adc_start = gpio::pin<gpio::port_b,  7, cfg::out_high>;
using adc_reset = gpio::pin<gpio::port_b,  6, cfg::out_high>;
using adc_mosi  = gpio::pin<gpio::port_b,  5, cfg::spi_af>;
using adc_miso  = gpio::pin<gpio::port_b,  4, cfg::spi_af_pullup>;
using adc_nss   = gpio::pin<gpio::port_a, 15, cfg::out_very_high>;
using adc_sck   = gpio::pin<gpio::port_a,  1, cfg::spi_af>;

namespace cfg
{
inline constexpr gpio::pin_config adc_drdy_in{
    .mode    = gpio::mode::input,
    .exti    = gpio::exti_mode::interrupt,
    .trigger = gpio::exti_trigger::falling};
} 
using adc_drdy = gpio::pin<gpio::port_a, 2, cfg::adc_drdy_in>;

inline constexpr spi::master_config adc_spi_cfg{
    .prescaler = spi::prescaler::div32,
    .phase     = spi::phase::second,
    .polarity  = spi::polarity::low,
    .datasize  = spi::datasize::bits8,
    .nss       = spi::nss_mode::software,
    .drdy      = spi::drdy_level::active_low};

using my_spi = spi::master<
    spi::spi1,
    adc_sck, adc_miso, adc_mosi, adc_nss, adc_drdy,
    adc_spi_cfg>;

inline constexpr drivers::hw_options adc_hw_opts{
    .spi_drdy_gated = true, .cs_setup_us = 1};

using adc = drivers::ads1262<
    my_spi,
    adc_nss,
    adc_drdy,
    adc_start,
    adc_reset,
    adc_hw_opts>;

using pt1000 = sensors::pt1000_channel<adc>;

// ============================================================================
//  Calibration: хранится во внешней flash, при старте копируется в RAM
// ============================================================================
namespace
{
constexpr uint32_t k_cal_addr = 0x03FFE000UL;   
constexpr std::array<sensors::calibration_point, 1> k_cal_table{{
    {-1.201484F, 0.0F},
}};

constexpr std::size_t k_cal_max   = 16;
constexpr std::size_t k_cal_words = 1U + 2U * k_cal_table.size();
static_assert(k_cal_table.size() <= k_cal_max);

std::array<sensors::calibration_point, k_cal_max> g_cal{};   // копия в RAM
std::size_t                                       g_cal_n = 0;
} // namespace

static void load_calibration_from_flash()
{
    std::array<uint32_t, k_cal_words> want{};
    want[0] = static_cast<uint32_t>(k_cal_table.size());
    for (std::size_t i = 0; i < k_cal_table.size(); ++i)
    {
        want[1 + 2 * i] = std::bit_cast<uint32_t>(k_cal_table[i].raw_c);
        want[2 + 2 * i] = std::bit_cast<uint32_t>(k_cal_table[i].ref_c);
    }

    std::array<uint32_t, 1U + 2U * k_cal_max> img{};
    const std::span<uint8_t> img_bytes{reinterpret_cast<uint8_t*>(img.data()), sizeof(img)};

    if (flash::read(k_cal_addr, img_bytes) != w25q::error::ok)
    {
        swo::out << "calibration: flash read failed\r\n";
        return;
    }

    if (!std::equal(want.begin(), want.end(), img.begin()))
    {
        const std::span<const uint8_t> want_bytes{
            reinterpret_cast<const uint8_t*>(want.data()), sizeof(want)};

        if (flash::erase_sector(k_cal_addr) != w25q::error::ok ||
            flash::program(k_cal_addr, want_bytes) != w25q::error::ok ||
            flash::read(k_cal_addr, img_bytes) != w25q::error::ok ||
            !std::equal(want.begin(), want.end(), img.begin()))
        {
            swo::out << "calibration: flash write failed\r\n";
            return;
        }
        swo::out << "calibration written to flash\r\n";
    }

    const uint32_t n = img[0];
    g_cal_n = (n <= k_cal_max) ? n : 0;   // 0xFFFFFFFF = стёртая flash
    for (std::size_t i = 0; i < g_cal_n; ++i)
    {
        g_cal[i] = {std::bit_cast<float>(img[1 + 2 * i]),
                    std::bit_cast<float>(img[2 + 2 * i])};
    }
    swo::out << "calibration loaded, points=" << static_cast<uint32_t>(g_cal_n) << "\r\n";
}

namespace
{
constinit spsc_queue<sensors::reading, 8> g_readings;
constinit std::atomic<uint32_t>           g_dropped_readings{0};
} // namespace

static void on_reading(const sensors::reading& r) noexcept
{
    if (!g_readings.push(r))
    {
        g_dropped_readings.fetch_add(1U, std::memory_order_relaxed);
    }
}

[[nodiscard]] static bool start_temperature_channel()
{
    for (uint32_t attempt = 1; attempt <= k_adc_setup_attempts; ++attempt)
    {
        auto e = pt1000::setup();                       // default channel_config
        if (e == sensors::pt1000_error::ok) { e = pt1000::set_calibration({g_cal.data(), g_cal_n}); }
        if (e == sensors::pt1000_error::ok) { e = pt1000::start_streaming(&on_reading); }
        if (e == sensors::pt1000_error::ok)
        {
            swo::out << "pt1000 ok, rref_ohms="
                     << static_cast<uint32_t>(pt1000::rref_ohms()) << "\r\n";
            return true;
        }
        const auto m = adc::last_mismatch();
        swo::out << "pt1000 setup failed, attempt=" << attempt
                 << " err=" << static_cast<uint32_t>(e)
                 << " adc_err=" << static_cast<uint32_t>(pt1000::last_adc_error())
                   << "mismatch reg=" << swo::hex(uint32_t{m.reg})
                   << " exp=" << swo::hex(uint32_t{m.expected})
                   << " got=" << swo::hex(uint32_t{m.actual}) 
                   << " step=" << static_cast<uint32_t>(pt1000::last_setup_step())
                   << " rref_x10=" << static_cast<uint32_t>(static_cast<int32_t>(pt1000::rref_ohms() * 10.0F))<< "\r\n";
    }
    return false;
}

static void service_temperature()
{
    while (const auto r = g_readings.pop())
    {
        using sensors::sample_status;

        switch (r->status)
        {
        case sample_status::ok:
            g_control.on_temperature(
                r->celsius, static_cast<uint32_t>(clock::millis().count()));
            break;

        case sample_status::settling:
            break; 

        case sample_status::sensor_fault:
            swo::out << "pt1000 sensor fault (open/short/out of range)\r\n";
            break;

        case sample_status::crc_error:
        case sample_status::transfer_error:
            swo::out << "pt1000 sample error=" << static_cast<uint32_t>(r->status) << "\r\n";
            break;
        }
    }
}
// ============================================================================
// Main
// ============================================================================

int main()
{
    clock::init();
    clock::dwt_init();
    clock::systick_init<1000>();
    
    crc::peripheral::init(crc::crc32);
    
    NVIC_SetPriority(GPDMA1_Channel9_IRQn, 5);
    NVIC_EnableIRQ(GPDMA1_Channel9_IRQn);
      if (const auto e = flash::init(); e == w25q::error::ok)
    {
        swo::out << "flash init ok\r\n";
        if constexpr (k_run_flash_test) { test_flash(); }
        load_calibration_from_flash();
        if (!g_log.mount()) { swo::out << "log: flash read failed\r\n"; }
        else { swo::out << "log records=" << g_log.size() << "\r\n"; }
    }
    else
    {
        swo::out << "flash init failed, err=" << static_cast<uint32_t>(e) << "\r\n";
    }

    my_spi::init();
    NVIC_SetPriority(EXTI2_IRQn, 3);
    NVIC_EnableIRQ(EXTI2_IRQn);
    if (!start_temperature_channel())
    {
        swo::out << "running without temperature channel\r\n";
    }

    fdcan_pins_init();
    const fdcan::Config can_cfg{
        .timing = {
            .nominal = {.prescaler = 4, .sjw = 4, .seg1 = 17, .seg2 = 6},
            .data    = {.prescaler = 2, .sjw = 6, .seg1 = 17, .seg2 = 6}}, //ЗАМЕНИТЬ ПРЕСКЕЙЛЕР НА 1 В РЕАЛЬНОМ ПРОЕКТЕ 
        .mode = fdcan::Mode::Normal};

    if (const auto e = fdcan::Fdcan1::init(can_cfg); e != fdcan::Error::Ok)
    {
        swo::out << "fdcan init failed, err=" << static_cast<uint32_t>(e) << "\r\n";
    }

    wdg::Iwdg::init<
            wdg::IwdgPrescaler::div256,
            4095,
            4095,
            100,
            wdg::Ewi::enable>();

    while (true)
    {
            service_temperature();
            service_can();
            g_hcan.tick(clock::millis().count(), k_hcan_tick_period_ms);
            g_control.poll(static_cast<uint32_t>(clock::millis().count()));
            wdg::Iwdg::refresh();
            __disable_irq();
            if (!g_control.needs_cpu()) { __WFI(); }
            __enable_irq();
    }
}

// ============================================================================
// Interrupts
// ============================================================================
extern "C" void EXTI2_IRQHandler()      { my_spi::drdy_exti_handler(); }
extern "C" void SPI1_IRQHandler()       { my_spi::irq_handler(); }
extern "C" void OCTOSPI1_IRQHandler()   { flash::irq_handler(); }
extern "C" void GPDMA1_Channel9_IRQHandler()  { flash_controller::dma_rx_irq_handler(); }
// extern "C" void GPDMA1_Channel10_IRQHandler() { flash_controller::dma_tx_irq_handler(); }
extern "C" void FDCAN1_IT0_IRQHandler() { fdcan::Fdcan1::irq_handler(); }