// Spike models of the three Prism devices the runner uses, so Spike can run the
// same ELF file as the board. bench.py compiles and loads this library.
//
//   prism_uart,<base>            TX goes to stdout; always ready to send
//   prism_timer,<base>,<scale>   MTIME = hart 0's retired instructions * scale
//   prism_irq,<base>             ignores writes: Spike starts every hart by itself
#include <riscv/abstract_device.h>
#include <riscv/dts.h>
#include <riscv/processor.h>
#include <riscv/sim.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static bool reply(uint32_t value, size_t len, uint8_t *bytes)
{
    if (len != 4) {
        return false;
    }
    memcpy(bytes, &value, 4);
    return true;
}

class prism_uart_t : public abstract_device_t {
public:
    bool load(reg_t offset, size_t len, uint8_t *bytes) override
    {
        switch (offset) {
            case 0x8: return reply(1, len, bytes);   // STATUS.TX_READY
            case 0xc: return reply(868, len, bytes); // DIVIDER: 100 MHz / 115200
            default: return reply(0, len, bytes);
        }
    }
    bool store(reg_t offset, size_t len, const uint8_t *bytes) override
    {
        if (offset == 0 && len == 4) {
            putchar(bytes[0]);
            fflush(stdout);
        }
        return len == 4;
    }
    reg_t size() override { return 0x1000; }
};

class prism_timer_t : public abstract_device_t {
public:
    prism_timer_t(const sim_t *sim, uint64_t scale) : sim(const_cast<sim_t *>(sim)), scale(scale) {}
    bool load(reg_t offset, size_t len, uint8_t *bytes) override
    {
        uint64_t time = sim->get_core(0)->get_state()->minstret->read() * scale;
        switch (offset) {
            case 0x0: return reply(uint32_t(time), len, bytes);
            case 0x4: return reply(uint32_t(time >> 32), len, bytes);
            default: return reply(0, len, bytes);
        }
    }
    bool store(reg_t, size_t len, const uint8_t *) override { return len == 4; }
    reg_t size() override { return 0x1000; }

private:
    sim_t *sim;
    uint64_t scale;
};

class prism_irq_t : public abstract_device_t {
public:
    bool load(reg_t, size_t len, uint8_t *bytes) override { return reply(0, len, bytes); }
    bool store(reg_t, size_t len, const uint8_t *) override { return len == 4; }
    reg_t size() override { return 0x1000; }
};

static reg_t number(const std::vector<std::string> &args, size_t index)
{
    return std::stoull(args.at(index), nullptr, 0);
}

static prism_uart_t *prism_uart_parse(const void *, const sim_t *, reg_t *base, const std::vector<std::string> &args)
{
    *base = number(args, 0);
    return new prism_uart_t();
}

static std::string prism_uart_dts(const sim_t *, const std::vector<std::string> &)
{
    return "";
}

static prism_timer_t *prism_timer_parse(const void *, const sim_t *sim, reg_t *base, const std::vector<std::string> &args)
{
    *base = number(args, 0);
    return new prism_timer_t(sim, number(args, 1));
}

static std::string prism_timer_dts(const sim_t *, const std::vector<std::string> &)
{
    return "";
}

static prism_irq_t *prism_irq_parse(const void *, const sim_t *, reg_t *base, const std::vector<std::string> &args)
{
    *base = number(args, 0);
    return new prism_irq_t();
}

static std::string prism_irq_dts(const sim_t *, const std::vector<std::string> &)
{
    return "";
}

REGISTER_DEVICE(prism_irq, prism_irq_parse, prism_irq_dts)
REGISTER_DEVICE(prism_uart, prism_uart_parse, prism_uart_dts)
REGISTER_DEVICE(prism_timer, prism_timer_parse, prism_timer_dts)
