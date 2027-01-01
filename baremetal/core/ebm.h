/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#ifndef EBM_H
#define EBM_H
typedef unsigned char u8;
typedef unsigned int u32;
#define REG(a) (*(volatile u32 *)(a))
#define BIT(k) (1u<<(k))
u32 cycles(void);
void delay_us(u32);
void halt(void) __attribute__((noreturn)); /* S3 and C3 send their log first */
/* put, text, number and line give up on a byte after 0.2 s if the PC does not read it: it is lost without
 * notice. For data that must arrive use drivers/capture_stream.h. */
void put(u8);
void flush(void);
void text(const char *);
void number(u32);
void field(const char *, u32);
void line(const char *,u32);
void newline(void);
/* Wait for one byte from the PC: 'G' starts the program, with no time limit. 6 confirms a packet, within 10 s. The classic
 * ESP32 waits for neither. */
void command(u8);
void serial_init(void);
void send_log(void);
void save_log(void);
void last_log(void);
u32 sof_cycles(void);
/* Raw reading of the chip's temperature sensor. Outside these limits it stops the program. The upper one is about 65 degrees
 * Celsius on S3 and C3, and 63 on the classic ESP32. */
#ifdef LX6
enum { TEMP_LOW=32, TEMP_HIGH=145 };
#else
enum { TEMP_LOW=1, TEMP_HIGH=195 };
#endif
u32 temperature(void);
int safe_temp(void);
u32 flash_bytes(void);
u32 core_voltage(void);
u32 analog_bus(u32);
u32 adc_start_value(void);
u32 xip_run(u32);
int xip_test(void);
int multicore_test(void);
void irq_start(u32);
void irq_stop(void);
u32 irq_count(void);
int irq_test(void);
int psram_test(void);
void capture(void);
u32 crc(u32,const u8 *,u32);
void frames(const u8 *,u32,u32);
int main(void);
#endif
