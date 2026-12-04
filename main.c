// ============================================================================
// STEP 11: ONE BOARD does everything: Tiva mounted on the EduARM, with the
// rover sensors, motor driver and OLED connected to the Tiva's FREE pins.
//
// FLOW
// 1. Rover drives with cute eyes. Object closer than STOP_DISTANCE -> stop.
// 2. Greeting, 8 seconds of temperature readings.
// 3. (OLED: "Please put your hand in front of the temperature sensor")
// Warm enough to be a person (2 C above the room)?
// YES -> the OLED asks for a finger on the MAX30102 (15 s measuring),
// then asks the registration number and 7 questions (answers on
// the EduARM keypad), then shows temperature, pulse and SpO2
// together for 5 seconds.
// NO -> "No hand detected" for 2 seconds, no questions.
// 4. Rover drives on ("Moving forward", then eyes).
// 5. ANY TIME while driving: an IR sensor sees no table -> stop, spin right for
// TURN_TIME_MS (about 180 degrees), drive on.
//
// Startup : the EduARM startup file (Port C line points to GPIOPortC_Handler)
// Clock : 16 MHz (default after reset, we do not change it)
// Optimization: -O0
//
// THE EduARM USES THESE TIVA PINS (do NOT connect anything else to them):
// PA4-PA7, PB0-PB7, PC4-PC7, PD0, PD3, PE0-PE3, PF2
//
// WIRING (all on pins the EduARM does NOT use):
// OLED : GND->GND, VDD->3V3, SCL->PA2, SDA->PA3
// MLX90614 : VIN->3V3, GND->GND, SCL->PE4, SDA->PE5
// MAX30102 : VIN->3V3, GND->GND, SCL->PE4, SDA->PE5 (same wires as the MLX90614),
// INT -> not connected
// HC-SR04 : VCC->3V3 (or 5 V + divider on ECHO), GND->GND, TRIG->PD2, ECHO->PD6
// L298N : IN1 -> PF3 (left forward) IN2 -> PD7 (left backward)
// IN3 -> PB4 (right forward) IN4 -> PB5 (right backward)
// ENA and ENB joined together -> PF1 (speed, PWM)
// IR edge : left IR OUT -> PF4, right IR OUT -> PF0, VCC -> 3V3, GND -> GND
// (ENA/ENB jumper caps OFF) L298N GND joined to Tiva GND
// (PB4 and PB5 also go to the EduARM 7-segment display, which is switched off, so that is OK.)
// Laptop console: the Tiva USB cable (UART0 on PA0/PA1), 115200 baud.
// ============================================================================

#include <stdint.h>
#include "inc/tm4c123gh6pm.h"

#define MLX_ADDR 0x5A // The sensor's "house number" on the I2C wires
#define MLX_CMD_TA 0x06 // Command = "give me the AMBIENT (room) temperature"
#define MLX_CMD_TOBJ 0x07 // Command = "give me the OBJECT temperature"

// ---- settings you can change ----
#define PWM_LOAD 15999 // PWM period: 16 MHz / 16000 = 1 kHz
#define DRIVE_SPEED 40 // rover speed in percent
#define TURN_SPEED 40 // speed while turning around at a table edge
#define TURN_TIME_MS 3000 // how long the right turn lasts (tune this for a 180 degree turn)
#define USE_EDGE_SENSORS 1 // 1 = use the two IR table-edge sensors. 0 = ignore them (for testing on a desk)
#define TURN_RIGHT 1 // 1 = turn right. If it turns LEFT, change this to 0
#define EDGE_MASK 0x10 // which IR pins to use: 0x10 = LEFT only (PF4), 0x01 = RIGHT only (PF0), 0x11 = both
#define EDGE_IS_HIGH 1 // 1 = IR module output goes HIGH at an edge (nothing below).
// If the robot turns while still on the table, change to 0
#define STOP_DISTANCE 2500 // stop when closer than this (hundredths of cm: 1500 = 15 cm)
#define WAIT_READINGS 16 // 16 readings x 0.5 s = 8 seconds of waiting
#define FEVER_LIMIT 3780 // 100 F = 37.8 C (hundredths of a degree)
#define DETECT_DIFF 200 // object must be this much warmer than the room
// to count as a hand (200 = 2.00 C)
#define REG_DIGITS 5 // digits in the registration number
#define ANSWER_TIMEOUT 30000 // give up if the patient presses nothing for this many ms
#define MSG_FRAMES 25 // "Moving forward" stays this many loops before the eyes start
#define I2C_DLY Delay_us(1) // OLED wire speed. If the picture is garbled, use Delay_us(2)
#define OLED_ADDR 0x78 // OLED "house number" (0x3C shifted left by 1)
#define SCL_HIGH (GPIO_PORTA_DATA_R |= 0x04) // PA2
#define SCL_LOW (GPIO_PORTA_DATA_R &= ~0x04)
#define SDA_HIGH (GPIO_PORTA_DATA_R |= 0x08) // PA3
#define SDA_LOW (GPIO_PORTA_DATA_R &= ~0x08)


// ---------------------------------------------------------------------------
// UART0 = the USB cable to the laptop (so we can PRINT numbers)
// Same settings as your earlier labs: 115200 baud at 16 MHz.
// ---------------------------------------------------------------------------
void UART0_Init(void)
{
SYSCTL_RCGCUART_R |= 0x01; // switch ON the clock of UART0
SYSCTL_RCGCGPIO_R |= 0x01; // switch ON the clock of Port A
while ((SYSCTL_PRGPIO_R & 0x01) == 0)
{
} // wait until Port A is awake

GPIO_PORTA_AFSEL_R |= 0x03; // PA0, PA1 will be used by a peripheral
GPIO_PORTA_PCTL_R &= ~0xFF;
GPIO_PORTA_PCTL_R |= 0x11; // ...and that peripheral is UART
GPIO_PORTA_DEN_R |= 0x03; // make PA0, PA1 digital

UART0_CTL_R = 0; // UART off while we set it up
UART0_IBRD_R = 8; // baud rate = 115200
UART0_FBRD_R = 44;
UART0_LCRH_R = 0x70; // 8 bits, FIFO on
UART0_CTL_R = 0x301; // UART on, TX on, RX on
}

// Send ONE letter to the laptop
void UART0_Char(char c)
{
while (UART0_FR_R & 0x20)
{
} // wait while the "outbox" is full
UART0_DR_R = c; // put the letter in the outbox
}

// Send a whole word, e.g. "Hello"
void UART0_Str(char *s)
{
while (*s != 0) // 0 marks the end of a word
{
UART0_Char(*s);
s++;
}
}

// Print a temperature given in HUNDREDTHS of a degree.
// Example: 3661 prints as 36.61
// (we use whole numbers because they are simple and fast)
void UART0_Temp(int32_t hundredths)
{
int32_t whole;
int32_t part;

if (hundredths < 0)
{
UART0_Char('-');
hundredths = -hundredths;
}

whole = hundredths / 100; // 3661 / 100 = 36
part = hundredths % 100; // 3661 % 100 = 61

if (whole >= 100)
{
UART0_Char('0' + (whole / 100));
}
if (whole >= 10)
{
UART0_Char('0' + ((whole / 10) % 10));
}
UART0_Char('0' + (whole % 10));
UART0_Char('.');
UART0_Char('0' + (part / 10));
UART0_Char('0' + (part % 10));
}

// Print a whole number (can be negative), for example -1 or 72 or 123456
void UART0_Int(int32_t v)
{
char digits[12];
int n = 0;

if (v < 0)
{
UART0_Char('-');
v = -v;
}
if (v == 0)
{
UART0_Char('0');
}
while (v > 0)
{
digits[n++] = '0' + (v % 10); // collect digits from the right
v = v / 10;
}
while (n > 0)
{
n--;
UART0_Char(digits[n]); // print them from the left
}
}


// ---------------------------------------------------------------------------
// I2C2 = the 2-wire "telephone line" to the MLX90614 sensor.
// PE4 = SCL (the clock wire) PE5 = SDA (the data wire)
// ---------------------------------------------------------------------------
void I2C2_Init(void)
{
SYSCTL_RCGCI2C_R |= 0x04; // switch ON the clock of I2C2
SYSCTL_RCGCGPIO_R |= 0x10; // switch ON the clock of Port E
while ((SYSCTL_PRGPIO_R & 0x10) == 0)
{
} // wait until Port E is awake
while ((SYSCTL_PRI2C_R & 0x04) == 0)
{
} // wait until I2C2 is awake

GPIO_PORTE_AFSEL_R |= 0x30; // PE4, PE5 used by a peripheral (I2C)
GPIO_PORTE_ODR_R |= 0x20; // PE5 (SDA) must be "open drain"
GPIO_PORTE_DEN_R |= 0x30; // make PE4, PE5 digital
GPIO_PORTE_PCTL_R &= ~0x00FF0000; // clear the old setting of PE4, PE5
GPIO_PORTE_PCTL_R |= 0x00330000; // choose I2C for PE4, PE5

I2C2_MCR_R = 0x10; // I2C2 acts as the MASTER (the boss)
I2C2_MTPR_R = 7; // speed = 16 MHz / (2*(1+7)*10) = 100 kHz
}

// Ask the sensor for one number. Returns the RAW 16-bit number,
// or 0xFFFF if something went wrong.
// Raw number x 0.02 = temperature in Kelvin.
uint16_t MLX_ReadRaw(uint8_t command)
{
uint8_t low;
uint8_t high;

// ---- Part A: tell the sensor WHICH number we want ----
I2C2_MSA_R = (MLX_ADDR << 1) | 0; // house number + "I want to WRITE"
I2C2_MDR_R = command; // the message: 0x06 or 0x07
I2C2_MCS_R = 0x03; // START + send (no STOP yet)
while (I2C2_MCS_R & 0x01)
{
} // wait until sending is finished
if (I2C2_MCS_R & 0x0E) // did anything go wrong?
{
I2C2_MCS_R = 0x04; // send STOP to free the wires
return 0xFFFF;
}

// ---- Part B: listen to the answer (3 bytes: low, high, checksum) ----
I2C2_MSA_R = (MLX_ADDR << 1) | 1; // house number + "I want to READ"

I2C2_MCS_R = 0x0B; // repeated START + receive + ACK
while (I2C2_MCS_R & 0x01)
{
}
low = I2C2_MDR_R; // 1st byte = low half of the number

I2C2_MCS_R = 0x09; // receive + ACK
while (I2C2_MCS_R & 0x01)
{
}
high = I2C2_MDR_R; // 2nd byte = high half of the number

I2C2_MCS_R = 0x05; // receive the checksum + STOP
while (I2C2_MCS_R & 0x01)
{
}
// (we ignore the checksum byte for now)

if (high & 0x80) // sensor says "my number is bad"
{
return 0xFFFF;
}

return ((uint16_t)high << 8) | low; // glue the two halves together
}


// ---------------------------------------------------------------------------
// SysTick = a stopwatch that counts DOWN 16 times every microsecond
// (we only use it as a stopwatch, no interrupt needed)
// ---------------------------------------------------------------------------
void SysTick_Init(void)
{
NVIC_ST_CTRL_R = 0; // stopwatch off while we set it up
NVIC_ST_RELOAD_R = 0x00FFFFFF; // count down from the biggest number
NVIC_ST_CURRENT_R = 0; // clear it
NVIC_ST_CTRL_R = 0x05; // ON, using the 16 MHz clock
}

// Wait for "us" microseconds (us must be less than 1,000,000)
void Delay_us(uint32_t us)
{
uint32_t start = NVIC_ST_CURRENT_R;
uint32_t ticks = us * 16; // 16 stopwatch counts = 1 microsecond

while (((start - NVIC_ST_CURRENT_R) & 0x00FFFFFF) < ticks)
{
}
}

// Wait for "ms" milliseconds
void Delay_ms(uint32_t ms)
{
while (ms > 0)
{
Delay_us(1000);
ms--;
}
}


// ---------------------------------------------------------------------------
// HC-SR04 = the "bat" sensor.
// PD2 = TRIG (we SHOUT: a 10 microsecond pulse)
// PD6 = ECHO (the sensor tells us how long the sound took to come back)
// ---------------------------------------------------------------------------
void HCSR04_Init(void)
{
SYSCTL_RCGCGPIO_R |= 0x08; // switch ON the clock of Port D
while ((SYSCTL_PRGPIO_R & 0x08) == 0)
{
} // wait until Port D is awake

GPIO_PORTD_DIR_R |= 0x04; // PD2 = OUTPUT (trig)
GPIO_PORTD_DIR_R &= ~0x40; // PD6 = INPUT (echo)
GPIO_PORTD_DEN_R |= 0x44; // make PD2, PD6 digital
}

// Measure the distance. Answer is in HUNDREDTHS of a cm (2340 = 23.40 cm).
// Returns 0xFFFFFFFF if no echo came back (nothing in front / too far).
uint32_t HCSR04_Read(void)
{
uint32_t t0;
uint32_t t1;
uint32_t ticks;

// ---- 1) Shout: a 10 microsecond pulse on TRIG ----
GPIO_PORTD_DATA_R &= ~0x04;
Delay_us(2);
GPIO_PORTD_DATA_R |= 0x04;
Delay_us(10);
GPIO_PORTD_DATA_R &= ~0x04;

// ---- 2) Wait for ECHO to go HIGH (sound has left) - give up after 30 ms ----
t0 = NVIC_ST_CURRENT_R;
while ((GPIO_PORTD_DATA_R & 0x40) == 0)
{
if (((t0 - NVIC_ST_CURRENT_R) & 0x00FFFFFF) > 480000)
{
return 0xFFFFFFFF;
}
}

// ---- 3) Start the stopwatch, wait for ECHO to go LOW (sound came back) ----
t0 = NVIC_ST_CURRENT_R;
while ((GPIO_PORTD_DATA_R & 0x40) != 0)
{
if (((t0 - NVIC_ST_CURRENT_R) & 0x00FFFFFF) > 480000)
{
return 0xFFFFFFFF;
}
}
t1 = NVIC_ST_CURRENT_R;

// ---- 4) Turn time into distance ----
// ticks / 16 = microseconds the echo was HIGH
// distance in cm = microseconds / 58
// so distance in hundredths of cm = ticks * 100 / (16 * 58) = ticks * 100 / 928
ticks = (t0 - t1) & 0x00FFFFFF;
return (ticks * 100) / 928;
}


// ---------------------------------------------------------------------------
// MOTORS: each side now has its OWN two direction wires, so the rover can also
// spin on the spot.
// PF3 = IN1 (left side forward) PD7 = IN2 (left side backward)
// PB4 = IN3 (right side forward) PB5 = IN4 (right side backward)
// PF1 = speed, PWM (goes to ENA and ENB joined together)
// ---------------------------------------------------------------------------
void Motor_Init(void)
{
SYSCTL_RCGCGPIO_R |= 0x2A; // switch ON the clocks of Port B, Port D, Port F
while ((SYSCTL_PRGPIO_R & 0x2A) != 0x2A)
{
}

// ---- PD7 is special (it can also be the NMI pin), so it must be unlocked ----
GPIO_PORTD_LOCK_R = 0x4C4F434B; // the "unlock" code
GPIO_PORTD_CR_R |= 0x80; // allow changes to PD7

// ---- the four direction pins = plain outputs, LOW = stopped ----
GPIO_PORTF_DIR_R |= 0x08; // PF3
GPIO_PORTF_DEN_R |= 0x08;
GPIO_PORTF_DATA_R &= ~0x08;
GPIO_PORTD_DIR_R |= 0x80; // PD7
GPIO_PORTD_DEN_R |= 0x80;
GPIO_PORTD_DATA_R &= ~0x80;
GPIO_PORTB_DIR_R |= 0x30; // PB4, PB5
GPIO_PORTB_DEN_R |= 0x30;
GPIO_PORTB_DATA_R &= ~0x30;

// ---- speed pin PF1 = PWM module 1, generator 2 (output B = M1PWM5) ----
SYSCTL_RCGCPWM_R |= 0x02; // switch ON the clock of PWM module 1
while ((SYSCTL_PRPWM_R & 0x02) == 0)
{
}

GPIO_PORTF_AFSEL_R |= 0x02; // PF1 used by a peripheral
GPIO_PORTF_PCTL_R &= ~0x000000F0;
GPIO_PORTF_PCTL_R |= 0x00000050; // ...and that peripheral is PWM
GPIO_PORTF_DEN_R |= 0x02; // make PF1 digital

PWM1_2_CTL_R = 0; // generator off while we set it up
PWM1_2_GENB_R = 0x0000080C; // PF1: HIGH at start, LOW at the compare point
PWM1_2_LOAD_R = PWM_LOAD; // period = 1 kHz
PWM1_2_CMPB_R = PWM_LOAD; // speed 0 for now
PWM1_2_CTL_R = 0x01; // generator ON
PWM1_ENABLE_R = 0x20; // output PWM5 (PF1) ON
}

// Set the speed of both sides: 0 to 100 (percent)
void Motor_Speed(uint32_t percent)
{
uint32_t onTime;

if (percent > 100)
{
percent = 100;
}
onTime = (PWM_LOAD * percent) / 100;
if (onTime >= PWM_LOAD) // 100% would make the compare value 0,
{ // which the PWM hardware handles badly,
onTime = PWM_LOAD - 1; // so stay just under 100%
}
PWM1_2_CMPB_R = PWM_LOAD - onTime; // bigger onTime = smaller compare value
}

// Set the 4 direction wires in one go: left forward / left back / right forward / right back
void Motor_Set(int lf, int lb, int rf, int rb)
{
if (lf) { GPIO_PORTF_DATA_R |= 0x08; } else { GPIO_PORTF_DATA_R &= ~0x08; }
if (lb) { GPIO_PORTD_DATA_R |= 0x80; } else { GPIO_PORTD_DATA_R &= ~0x80; }
if (rf) { GPIO_PORTB_DATA_R |= 0x10; } else { GPIO_PORTB_DATA_R &= ~0x10; }
if (rb) { GPIO_PORTB_DATA_R |= 0x20; } else { GPIO_PORTB_DATA_R &= ~0x20; }
}

void Motor_Forward(void)
{
Motor_Set(1, 0, 1, 0); // both sides forward
}

void Motor_Backward(void)
{
Motor_Set(0, 1, 0, 1); // both sides backward
}

void Motor_Stop(void)
{
Motor_Set(0, 0, 0, 0); // all four LOW = stop
}

// Spin on the spot to the right: left side forward, right side backward
void Motor_SpinRight(void)
{
if (TURN_RIGHT == 1)
{
Motor_Set(1, 0, 0, 1);
}
else
{
Motor_Set(0, 1, 1, 0); // the other way round (turn left)
}
}

// ---------------------------------------------------------------------------
// FONT: every letter is 5 columns of dots. Each number = one column,
// the lowest bit is the TOP dot. Table starts at the space character (ASCII 32).
// ---------------------------------------------------------------------------
const uint8_t font5x7[95][5] =
{
{0x00,0x00,0x00,0x00,0x00}, // space
{0x00,0x00,0x5F,0x00,0x00}, // !
{0x00,0x07,0x00,0x07,0x00}, // "
{0x14,0x7F,0x14,0x7F,0x14}, // #
{0x24,0x2A,0x7F,0x2A,0x12}, // $
{0x23,0x13,0x08,0x64,0x62}, // %
{0x36,0x49,0x56,0x20,0x50}, // &
{0x00,0x08,0x07,0x03,0x00}, // '
{0x00,0x1C,0x22,0x41,0x00}, // (
{0x00,0x41,0x22,0x1C,0x00}, // )
{0x2A,0x1C,0x7F,0x1C,0x2A}, // *
{0x08,0x08,0x3E,0x08,0x08}, // +
{0x00,0x80,0x70,0x30,0x00}, // ,
{0x08,0x08,0x08,0x08,0x08}, // -
{0x00,0x00,0x60,0x60,0x00}, // .
{0x20,0x10,0x08,0x04,0x02}, // /
{0x3E,0x51,0x49,0x45,0x3E}, // 0
{0x00,0x42,0x7F,0x40,0x00}, // 1
{0x72,0x49,0x49,0x49,0x46}, // 2
{0x21,0x41,0x49,0x4D,0x33}, // 3
{0x18,0x14,0x12,0x7F,0x10}, // 4
{0x27,0x45,0x45,0x45,0x39}, // 5
{0x3C,0x4A,0x49,0x49,0x31}, // 6
{0x41,0x21,0x11,0x09,0x07}, // 7
{0x36,0x49,0x49,0x49,0x36}, // 8
{0x46,0x49,0x49,0x29,0x1E}, // 9
{0x00,0x00,0x14,0x00,0x00}, // :
{0x00,0x40,0x34,0x00,0x00}, // ;
{0x00,0x08,0x14,0x22,0x41}, // <
{0x14,0x14,0x14,0x14,0x14}, // =
{0x00,0x41,0x22,0x14,0x08}, // >
{0x02,0x01,0x59,0x05,0x02}, // ?
{0x3E,0x41,0x5D,0x59,0x4E}, // @
{0x7E,0x11,0x11,0x11,0x7E}, // A
{0x7F,0x49,0x49,0x49,0x36}, // B
{0x3E,0x41,0x41,0x41,0x22}, // C
{0x7F,0x41,0x41,0x41,0x3E}, // D
{0x7F,0x49,0x49,0x49,0x41}, // E
{0x7F,0x09,0x09,0x09,0x01}, // F
{0x3E,0x41,0x41,0x51,0x73}, // G
{0x7F,0x08,0x08,0x08,0x7F}, // H
{0x00,0x41,0x7F,0x41,0x00}, // I
{0x20,0x40,0x41,0x3F,0x01}, // J
{0x7F,0x08,0x14,0x22,0x41}, // K
{0x7F,0x40,0x40,0x40,0x40}, // L
{0x7F,0x02,0x1C,0x02,0x7F}, // M
{0x7F,0x04,0x08,0x10,0x7F}, // N
{0x3E,0x41,0x41,0x41,0x3E}, // O
{0x7F,0x09,0x09,0x09,0x06}, // P
{0x3E,0x41,0x51,0x21,0x5E}, // Q
{0x7F,0x09,0x19,0x29,0x46}, // R
{0x26,0x49,0x49,0x49,0x32}, // S
{0x03,0x01,0x7F,0x01,0x03}, // T
{0x3F,0x40,0x40,0x40,0x3F}, // U
{0x1F,0x20,0x40,0x20,0x1F}, // V
{0x3F,0x40,0x38,0x40,0x3F}, // W
{0x63,0x14,0x08,0x14,0x63}, // X
{0x03,0x04,0x78,0x04,0x03}, // Y
{0x61,0x59,0x49,0x4D,0x43}, // Z
{0x00,0x7F,0x41,0x41,0x00}, // [
{0x02,0x04,0x08,0x10,0x20}, // backslash
{0x00,0x41,0x41,0x7F,0x00}, // ]
{0x04,0x02,0x01,0x02,0x04}, // ^
{0x40,0x40,0x40,0x40,0x40}, // _
{0x00,0x03,0x07,0x08,0x00}, // `
{0x20,0x54,0x54,0x54,0x78}, // a
{0x7F,0x48,0x44,0x44,0x38}, // b
{0x38,0x44,0x44,0x44,0x28}, // c
{0x38,0x44,0x44,0x48,0x7F}, // d
{0x38,0x54,0x54,0x54,0x18}, // e
{0x08,0x7E,0x09,0x01,0x02}, // f
{0x18,0xA4,0xA4,0xA4,0x7C}, // g
{0x7F,0x08,0x04,0x04,0x78}, // h
{0x00,0x44,0x7D,0x40,0x00}, // i
{0x20,0x40,0x44,0x3D,0x00}, // j
{0x7F,0x10,0x28,0x44,0x00}, // k
{0x00,0x41,0x7F,0x40,0x00}, // l
{0x7C,0x04,0x78,0x04,0x78}, // m
{0x7C,0x08,0x04,0x04,0x78}, // n
{0x38,0x44,0x44,0x44,0x38}, // o
{0xFC,0x18,0x24,0x24,0x18}, // p
{0x18,0x24,0x24,0x18,0xFC}, // q
{0x7C,0x08,0x04,0x04,0x08}, // r
{0x48,0x54,0x54,0x54,0x24}, // s
{0x04,0x3F,0x44,0x40,0x20}, // t
{0x3C,0x40,0x40,0x20,0x7C}, // u
{0x1C,0x20,0x40,0x20,0x1C}, // v
{0x3C,0x40,0x30,0x40,0x3C}, // w
{0x44,0x28,0x10,0x28,0x44}, // x
{0x4C,0x90,0x90,0x90,0x7C}, // y
{0x44,0x64,0x54,0x4C,0x44}, // z
{0x00,0x08,0x36,0x41,0x00}, // {
{0x00,0x00,0x77,0x00,0x00}, // |
{0x00,0x41,0x36,0x08,0x00}, // }
{0x02,0x01,0x02,0x04,0x02} // ~
};


// ---------------------------------------------------------------------------
// OLED: we make the I2C signals ourselves by switching PA2 (clock) and
// PA3 (data) HIGH and LOW in the right order ("bit-banging").
// I2C rule: to send 1 bit, put the bit on SDA, then pulse SCL high and low.
// ---------------------------------------------------------------------------
void OLED_PinsInit(void)
{
SYSCTL_RCGCGPIO_R |= 0x01; // switch ON the clock of Port A (already on)
while ((SYSCTL_PRGPIO_R & 0x01) == 0)
{
}
GPIO_PORTA_DIR_R |= 0x0C; // PA2, PA3 = outputs
GPIO_PORTA_DEN_R |= 0x0C; // make them digital
SCL_HIGH;
SDA_HIGH; // idle state of I2C = both HIGH
}

void OLED_Start(void) // "I am about to talk"
{
SDA_HIGH;
SCL_HIGH;
Delay_us(3);
SDA_LOW; // data falls while clock is high = START
Delay_us(3);
SCL_LOW;
}

void OLED_Stop(void) // "I am done talking"
{
SDA_LOW;
Delay_us(3);
SCL_HIGH;
Delay_us(3);
SDA_HIGH; // data rises while clock is high = STOP
Delay_us(3);
}

void OLED_WriteByte(uint8_t b)
{
int i;

for (i = 7; i >= 0; i--) // send the 8 bits, biggest first
{
if (b & (1 << i))
{
SDA_HIGH;
}
else
{
SDA_LOW;
}
I2C_DLY;
SCL_HIGH; // pulse the clock = "read this bit now"
I2C_DLY;
SCL_LOW;
}

SDA_LOW; // 9th clock = the ACK slot.
I2C_DLY; // We do not care about the answer.
SCL_HIGH;
I2C_DLY;
SCL_LOW;
}

// Send ONE command to the OLED (control byte 0x00 = "this is a command")
void OLED_Cmd(uint8_t c)
{
OLED_Start();
OLED_WriteByte(OLED_ADDR);
OLED_WriteByte(0x00);
OLED_WriteByte(c);
OLED_Stop();
}

void OLED_Init(void)
{
uint8_t init[] = {
0xFD, 0x12, // unlock the chip
0xAE, // display OFF
0xD5, 0xA0, // clock speed
0xA8, 0x3F, // 64 rows
0xD3, 0x00, // no vertical shift
0x40, // start at the first row
0xA1, // flip left-right (use 0xA0 if text is mirrored)
0xC8, // flip up-down (use 0xC0 if text is upside down)
0xDA, 0x12, // pin layout
0x81, 0xCF, // brightness
0xD9, 0xF1,
0xDB, 0x30,
0x20, 0x02, // "page" mode: 8 text lines of 8 dots
0xA4, // show what is in memory
0xA6, // normal (not inverted)
0xAF // display ON
};
uint32_t i;

Delay_ms(100); // let the OLED wake up
for (i = 0; i < sizeof(init); i++)
{
OLED_Cmd(init[i]);
}
}

// Write one TEXT LINE. page = line number 0..7 (0 is the top).
// The old text on that line is erased. A line holds up to 21 letters.
void OLED_Line(uint8_t page, const char *s)
{
uint8_t i;
uint8_t k;
uint8_t c;
uint8_t ended = 0;

OLED_Cmd(0xB0 | page); // choose the line
OLED_Cmd(0x00); // start at column 0 (low part)
OLED_Cmd(0x10); // start at column 0 (high part)

OLED_Start();
OLED_WriteByte(OLED_ADDR);
OLED_WriteByte(0x40); // control byte 0x40 = "now comes picture data"

for (i = 0; i < 21; i++)
{
if (ended == 0 && s[i] == 0)
{
ended = 1; // the word is over, fill with spaces
}

if (ended == 1)
{
c = ' ';
}
else
{
c = s[i];
}

if (c < 32 || c > 126)
{
c = '?';
}

for (k = 0; k < 5; k++)
{
OLED_WriteByte(font5x7[c - 32][k]);
}
OLED_WriteByte(0x00); // 1 empty column between letters
}
OLED_Stop();
}

void OLED_Clear(void)
{
uint8_t p;

for (p = 0; p < 8; p++)
{
OLED_Line(p, "");
}
}

// Turn a temperature in hundredths (3661) into text "36.61 C"
void Temp_ToText(int32_t hundredths, char *buf)
{
uint8_t n = 0;
int32_t whole;
int32_t part;

if (hundredths < 0)
{
buf[n++] = '-';
hundredths = -hundredths;
}
whole = hundredths / 100;
part = hundredths % 100;

if (whole >= 100)
{
buf[n++] = '0' + (whole / 100);
}
if (whole >= 10)
{
buf[n++] = '0' + ((whole / 10) % 10);
}
buf[n++] = '0' + (whole % 10);
buf[n++] = '.';
buf[n++] = '0' + (part / 10);
buf[n++] = '0' + (part % 10);
buf[n++] = ' ';
buf[n++] = 'C';
buf[n] = 0; // 0 marks the end of the word
}


// ---------------------------------------------------------------------------
// CUTE EYES
// fb[] = the "picture memory": 8 lines (pages) x 128 columns, 1 byte = 8 dots.
// Each frame we: clear fb, draw two rounded rectangles (the eyes), send fb
// to the OLED. Moving the rectangles a little each frame = animation.
// ---------------------------------------------------------------------------
#define EYE_W 36 // eye width in dots
#define EYE_H 40 // eye height in dots
#define EYE_GAP 10 // space between the eyes
#define EYE_LX 23 // left eye starts here: (128 - (36+10+36)) / 2

uint8_t fb[1024];

// where the eyes can look (offsets from the middle) - 7 choices
const int8_t lookX[7] = {0, -18, 18, 0, -14, 14, 0};
const int8_t lookY[7] = {0, 0, 0, -8, -7, -7, 6};
// eye height during a blink: closing, closed, opening
const uint8_t blinkSeq[5] = {28, 12, 4, 12, 28};

int eyeX = 0; // current look offset
int eyeY = 0;
int tgtX = 0; // where the eyes are heading
int tgtY = 0;
int moveTimer = 30; // frames until the next look-around
int blinkStep = 0; // 0 = not blinking, 1..5 = blinking
int blinkTimer = 50; // frames until the next blink
int lid = 0; // how "smiley" the eyes are right now
int lidTgt = 0;
int happyTimer = 100;
uint32_t seed = 12345; // for random numbers

uint32_t Rand(void)
{
seed = seed * 1664525u + 1013904223u;
return seed >> 16;
}

// move "cur" one third of the way towards "tgt" (smooth, slowing down)
int Ease(int cur, int tgt)
{
int d = tgt - cur;
int step = d / 3;

if (step == 0)
{
step = d;
}
return cur + step;
}

void FB_Pixel(int x, int y, int on)
{
if (x < 0 || x > 127 || y < 0 || y > 63)
{
return;
}
if (on)
{
fb[(y >> 3) * 128 + x] |= (1 << (y & 7));
}
else
{
fb[(y >> 3) * 128 + x] &= ~(1 << (y & 7));
}
}

// filled rectangle with round corners (r = how round)
void FB_RoundRect(int x0, int y0, int w, int h, int r)
{
int x;
int y;
int dx;
int dy;
int px;
int py;

for (y = 0; y < h; y++)
{
for (x = 0; x < w; x++)
{
px = 2 * x + 1; // doubled numbers = no fractions needed
py = 2 * y + 1;
dx = 0;
dy = 0;
if (x < r)
{
dx = 2 * r - px;
}
else if (x >= w - r)
{
dx = px - 2 * (w - r);
}
if (y < r)
{
dy = 2 * r - py;
}
else if (y >= h - r)
{
dy = py - 2 * (h - r);
}
if (dx * dx + dy * dy <= 4 * r * r)
{
FB_Pixel(x0 + x, y0 + y, 1);
}
}
}
}

// cut a round bite out of the bottom of an eye = a smiling "^" eye
void FB_Smile(int ex, int bottom, int w, int amount)
{
int x;
int y;
int cx = ex + w / 2;
int cy = bottom + 24 - amount; // bite circle sits below the eye

for (y = bottom - amount; y <= bottom; y++)
{
for (x = ex; x < ex + w; x++)
{
if ((x - cx) * (x - cx) + (y - cy) * (y - cy) < 24 * 24)
{
FB_Pixel(x, y, 0);
}
}
}
}

// send the whole picture memory to the OLED
void FB_Send(void)
{
int p;
int k;

for (p = 0; p < 8; p++)
{
OLED_Start(); // choose line p, column 0
OLED_WriteByte(OLED_ADDR);
OLED_WriteByte(0x00);
OLED_WriteByte(0xB0 | p);
OLED_WriteByte(0x00);
OLED_WriteByte(0x10);
OLED_Stop();

OLED_Start(); // send the 128 columns of that line
OLED_WriteByte(OLED_ADDR);
OLED_WriteByte(0x40);
for (k = 0; k < 128; k++)
{
OLED_WriteByte(fb[p * 128 + k]);
}
OLED_Stop();
}
}

// Draw ONE frame of the eye animation. Call this again and again.
void Eyes_Frame(void)
{
int h;
int r;
int y0;
int k;
int i;

// ---- 1) look around now and then ----
moveTimer--;
if (moveTimer <= 0)
{
k = Rand() % 7;
tgtX = lookX[k];
tgtY = lookY[k];
moveTimer = 25 + Rand() % 50;
}
eyeX = Ease(eyeX, tgtX);
eyeY = Ease(eyeY, tgtY);

// ---- 2) blink now and then ----
h = EYE_H;
if (blinkStep > 0)
{
h = blinkSeq[blinkStep - 1];
blinkStep++;
if (blinkStep > 5)
{
blinkStep = 0;
}
}
else
{
blinkTimer--;
if (blinkTimer <= 0)
{
blinkStep = 1;
blinkTimer = 50 + Rand() % 100;
}
}

// ---- 3) smile for a moment, now and then ----
happyTimer--;
if (happyTimer <= 0)
{
if (lidTgt == 0)
{
lidTgt = 16;
happyTimer = 30 + Rand() % 20;
}
else
{
lidTgt = 0;
happyTimer = 150 + Rand() % 150;
}
}
if (lid < lidTgt)
{
lid += 4;
if (lid > lidTgt)
{
lid = lidTgt;
}
}
else if (lid > lidTgt)
{
lid -= 4;
if (lid < lidTgt)
{
lid = lidTgt;
}
}

// ---- 4) draw ----
for (i = 0; i < 1024; i++)
{
fb[i] = 0;
}
r = 8;
if (r > h / 2)
{
r = h / 2;
}
y0 = 32 + eyeY - h / 2;
FB_RoundRect(EYE_LX + eyeX, y0, EYE_W, h, r);
FB_RoundRect(EYE_LX + EYE_W + EYE_GAP + eyeX, y0, EYE_W, h, r);
if (lid > 0 && h == EYE_H)
{
FB_Smile(EYE_LX + eyeX, y0 + h - 1, EYE_W, lid);
FB_Smile(EYE_LX + EYE_W + EYE_GAP + eyeX, y0 + h - 1, EYE_W, lid);
}
FB_Send();
}


// ---------------------------------------------------------------------------
// KEYPAD (EduARM4): columns PC4-PC7 = inputs (interrupt), rows PE0-PE3 = outputs.
// Same keys as your quiz: digits 0-9, Y = SW4, N = SW8, every other key does nothing.
// ---------------------------------------------------------------------------
/* 'x' means "this key does nothing" */
const char keyMap[4][4] =
{
{ '1', '2', '3', 'Y' }, /* SW1 SW2 SW3 SW4 */
{ '4', '5', '6', 'N' }, /* SW5 SW6 SW7 SW8 */
{ '7', '8', '9', 'x' }, /* SW9 SW10 SW11 SW12 */
{ 'x', '0', 'x', 'x' } /* SW13 SW14 SW15 SW16 */
};

volatile int keyPressed = 0; /* the "doorbell rang" flag */

/* Runs by itself when any key is pressed */
void GPIOPortC_Handler(void)
{
GPIO_PORTC_IM_R &= ~0xF0; /* doorbell off, so bouncing cannot ring again */
GPIO_PORTC_ICR_R = 0xF0; /* say "I heard you" */
keyPressed = 1; /* tell main() */
}

/* Not used in this program. They are here only so the program builds with the
EduARM startup file that points to them (SysTick and Port F interrupts are never on). */
void SysTick_Handler(void)
{
}

void GPIOPortF_Handler(void)
{
}

void Keypad_Init(void)
{
SYSCTL_RCGCGPIO_R |= 0x14; // clocks of Port C and Port E
while ((SYSCTL_PRGPIO_R & 0x14) != 0x14)
{
}

/* ---- keypad columns: inputs with pull-up ---- */
GPIO_PORTC_DIR_R &= ~0xF0;
GPIO_PORTC_DEN_R |= 0xF0;
GPIO_PORTC_PUR_R |= 0xF0;

/* ---- keypad rows: open-drain outputs, all LOW while waiting ---- */
GPIO_PORTE_DIR_R |= 0x0F;
GPIO_PORTE_ODR_R |= 0x0F;
GPIO_PORTE_DEN_R |= 0x0F;
GPIO_PORTE_DATA_R &= ~0x0F;

/* ---- keypad interrupt: ring on falling edge (key going down) ---- */
GPIO_PORTC_IM_R &= ~0xF0;
GPIO_PORTC_IS_R &= ~0xF0;
GPIO_PORTC_IBE_R &= ~0xF0;
GPIO_PORTC_IEV_R &= ~0xF0;
GPIO_PORTC_ICR_R = 0xF0;
GPIO_PORTC_IM_R |= 0xF0;
NVIC_EN0_R |= (1 << 2); /* Port C is interrupt number 2 */

/* ---- switch the EduARM 7-segment display OFF (digit selects PA4-PA7 LOW) ---- */
GPIO_PORTA_DIR_R |= 0xF0;
GPIO_PORTA_DEN_R |= 0xF0;
GPIO_PORTA_DATA_R &= ~0xF0;
}

// throw away any key press that happened earlier
void Key_Flush(void)
{
keyPressed = 0;
GPIO_PORTC_ICR_R = 0xF0;
GPIO_PORTC_IM_R |= 0xF0;
}

// Wait for a key on the keypad. Returns '0'-'9', 'Y' or 'N',
// or 0 if nothing was pressed for timeoutMs milliseconds.
// Two ways to notice a press: the doorbell (interrupt) AND simply looking at the
// columns every millisecond. If the key is not found at the first look, we look again
// (up to 3 times), so short or light presses are not lost.
int keyScans = 0; // how many scans were done (used by the keypad test)
int keyRow = -1; // where the last scan found a key (-1 = none)
int keyCol = -1;
char keyLast = 'x'; // the last scan result, even if it was 'x'

char Key_Wait(uint32_t timeoutMs)
{
uint32_t waited = 0;
uint32_t lift;
char key;
int row;
int col;
int tryNo;

while (waited < timeoutMs)
{
if (keyPressed == 1 || (GPIO_PORTC_DATA_R & 0xF0) != 0xF0)
{
Delay_ms(10); /* let the key stop bouncing */

/* find the key: pull one row LOW at a time and look at the columns */
key = 'x';
keyRow = -1;
keyCol = -1;
for (tryNo = 0; tryNo < 3 && key == 'x'; tryNo++)
{
for (row = 0; row < 4; row++)
{
GPIO_PORTE_DATA_R = (GPIO_PORTE_DATA_R | 0x0F) & ~(1 << row);
Delay_ms(2);
for (col = 0; col < 4; col++)
{
if ((GPIO_PORTC_DATA_R & (0x10 << col)) == 0)
{
key = keyMap[row][col];
keyRow = row;
keyCol = col;
}
}
}
GPIO_PORTE_DATA_R &= ~0x0F; /* all rows LOW again */
Delay_ms(2);
if (key == 'x')
{
Delay_ms(5); /* not found yet: wait a moment, look again */
}
}
keyLast = key;
keyScans++;

lift = 0; /* wait for the finger to lift (max 2 s) */
while ((GPIO_PORTC_DATA_R & 0xF0) != 0xF0 && lift < 2000)
{
Delay_ms(1);
lift++;
}
Delay_ms(20);

keyPressed = 0;
GPIO_PORTC_ICR_R = 0xF0; /* forget rings made while scanning */
GPIO_PORTC_IM_R |= 0xF0; /* doorbell on again */

if (key != 'x')
{
return key;
}
}
Delay_ms(1);
waited++;
}
return 0;
}

// ---- the 7 questions as OLED lines (max 21 letters per line) ----
// answerType: 'B' = press Y or N, 'D' = press a number 0-9
const char *qLines[7][3] =
{
{ "Did you sleep well", "last night?", "" },
{ "Hours of sleep", "last night?", "" },
{ "How do you feel", "today? 0 = bad", "9 = great" },
{ "Did you exercise", "or run recently?", "" },
{ "Do you have a", "headache or pain?", "" },
{ "Do you feel dizzy", "or weak right now?", "" },
{ "How stressed are you?","0 = calm", "9 = a lot" }
};
const char answerType[7] = { 'B', 'D', 'D', 'B', 'B', 'B', 'D' };

// Asks the registration number and the 7 questions on the OLED.
// regNum gets the registration number (text), answer[] gets the 7 answers
// (letters 'Y' 'N' or '0'-'9').
// Returns 1 when finished, 0 if the patient stopped answering (timeout).
int Questionnaire(char *regNum, char *answer)
{
char key;
char typed[REG_DIGITS + 1];
char line[22];
int regCount = 0;
int q = 0;
int i;

Key_Flush();

// ---------------- registration number ----------------
OLED_Clear();
OLED_Line(0, "Registration number");
OLED_Line(5, "Use the keypad");
for (i = 0; i < REG_DIGITS; i++)
{
typed[i] = '_';
}
typed[REG_DIGITS] = 0;
OLED_Line(2, typed);

while (regCount < REG_DIGITS)
{
key = Key_Wait(ANSWER_TIMEOUT);
if (key == 0)
{
return 0; // nobody is answering
}
else if (key >= '0' && key <= '9')
{
regNum[regCount] = key;
typed[regCount] = key;
regCount++;
OLED_Line(2, typed);
}
else
{
// Y and N do nothing here
}
}
regNum[REG_DIGITS] = 0;

// ---------------- the 7 questions ----------------
while (q < 7)
{
OLED_Clear();
line[0] = 'Q';
line[1] = 'u';
line[2] = 'e';
line[3] = 's';
line[4] = 't';
line[5] = 'i';
line[6] = 'o';
line[7] = 'n';
line[8] = ' ';
line[9] = '1' + q;
line[10] = ' ';
line[11] = 'o';
line[12] = 'f';
line[13] = ' ';
line[14] = '7';
line[15] = 0;
OLED_Line(0, line);
OLED_Line(2, qLines[q][0]);
OLED_Line(3, qLines[q][1]);
OLED_Line(4, qLines[q][2]);
if (answerType[q] == 'B')
{
OLED_Line(6, "Press Y or N");
}
else
{
OLED_Line(6, "Press a number 0-9");
}

// wait for a valid answer
key = 0;
while (key == 0)
{
key = Key_Wait(ANSWER_TIMEOUT);
if (key == 0)
{
return 0; // nobody is answering
}
else if (answerType[q] == 'D' && (key < '0' || key > '9'))
{
key = 0; // wrong kind of key: ignore it
}
else if (answerType[q] == 'B' && key != 'Y' && key != 'N')
{
key = 0; // wrong kind of key: ignore it
}
else
{
// a good answer
}
}

answer[q] = key;
line[0] = 'Y';
line[1] = 'o';
line[2] = 'u';
line[3] = 'r';
line[4] = ' ';
line[5] = 'a';
line[6] = 'n';
line[7] = 's';
line[8] = 'w';
line[9] = 'e';
line[10] = 'r';
line[11] = ':';
line[12] = ' ';
line[13] = key;
line[14] = 0;
OLED_Line(6, line);
Delay_ms(700); // let the patient see the answer
q++;
}
return 1;
}

// ---------------------------------------------------------------------------
// PULSE MATH (no hardware here, only numbers)
// Every new sample (one RED number + one IR number) goes into Pulse_Add().
// After all samples, Pulse_Result() gives heart rate and SpO2.
//
// Idea 1, HEART RATE: the IR number wobbles up and down once per heartbeat.
// We find the moment it crosses its own average going up, once per
// beat, and measure the time between two crossings.
// Idea 2, OXYGEN: blood with oxygen and blood without oxygen swallow RED and
// IR light differently. R = (red wobble / red average) divided by
// (IR wobble / IR average). Then SpO2 = 110 - 25 x R (a rough
// textbook formula, NOT calibrated: good for a demo, not for a doctor).
// ---------------------------------------------------------------------------
#define SAMPLE_RATE 25 // samples per second (100 per second, averaged by 4)
#define MEASURE_SAMPLES 375
#define SETTLE_SAMPLES 50 // ignore the first 2 seconds (signal is settling)
#define MIN_GAP 8 // two beats are at least 8 samples (0.32 s) apart
#define MAX_GAP 40 // ...and at most 40 samples (1.6 s) apart
#define MIN_WOBBLE 15 // the wobble must be at least this big to count
#define MAX_INTERVALS 24

int32_t accRed; // running "average x 32" of the RED signal
int32_t accIr; // running "average x 32" of the IR signal
int32_t smooth; // IR wobble, a little smoothed
int32_t prevSmooth; // the same, one sample ago
int32_t lowest; // the lowest wobble since the last beat
int32_t lastBeat; // sample number of the last beat (-1 = none yet)
int32_t sampleNo; // how many samples we have seen
int32_t intervals[MAX_INTERVALS];
int nIntervals;
int64_t sumRed; // total of the red wobble
int64_t sumIr; // total of the IR wobble
uint64_t sumRed2; // total of (red wobble)^2
uint64_t sumIr2; // total of (IR wobble)^2
uint64_t sumDcRed; // total of red values
uint64_t sumDcIr; // total of IR values
uint32_t usedSamples;
uint32_t lastR1000; // R x 1000, kept only for the console printout

// Square root of a whole number (answer rounded down), done by trial and error
uint32_t ISqrt(uint64_t n)
{
uint64_t lo = 0;
uint64_t hi = 4294967295u;
uint64_t mid;

while (lo < hi)
{
mid = (lo + hi + 1) / 2;
if (mid * mid <= n)
{
lo = mid;
}
else
{
hi = mid - 1;
}
}
return (uint32_t)lo;
}

void Pulse_Reset(void)
{
smooth = 0;
prevSmooth = 0;
lowest = 0;
lastBeat = -1;
sampleNo = 0;
nIntervals = 0;
sumRed = 0;
sumIr = 0;
sumRed2 = 0;
sumIr2 = 0;
lastR1000 = 0;
sumDcRed = 0;
sumDcIr = 0;
usedSamples = 0;
}

void Pulse_Add(int32_t red, int32_t ir)
{
int32_t dcRed;
int32_t dcIr;
int32_t acRed;
int32_t acIr;
int32_t gap;

if (sampleNo == 0)
{
accRed = red * 8; // start the averages at the first value
accIr = ir * 8;
}
accRed = accRed + red - (accRed / 8); // quick average (about 0.3 seconds): follows
accIr = accIr + ir - (accIr / 8); // slow drift, so only the heartbeat is left
dcRed = accRed / 8;
dcIr = accIr / 8;

acRed = red - dcRed; // wobble = value minus its average
acIr 3n,m/.,m/.mm,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,m,,,,,.,/.'[]q'             +5rfvhj = ir - dcIr;
smooth = (smooth * 2 + acIr) / 3; // smooth out tiny noise

if (sampleNo >= SETTLE_SAMPLES)
{
usedSamples++;
sumRed += acRed;
sumIr += acIr;
sumRed2 += (uint64_t)((int64_t)acRed * acRed);
sumIr2 += (uint64_t)((int64_t)acIr * acIr);
sumDcRed += (uint64_t)red;
sumDcIr += (uint64_t)ir;

if (smooth < lowest)
{
lowest = smooth;
}

if (prevSmooth < 0 && smooth >= 0) // wobble just crossed zero going UP
{
if (lastBeat < 0) // the very first crossing
{
lastBeat = sampleNo;
lowest = 0;
}
else
{
gap = sampleNo - lastBeat;
if (gap >= MIN_GAP) // not too soon after the last one
{
if (gap <= MAX_GAP && lowest <= -MIN_WOBBLE && nIntervals < MAX_INTERVALS)
{
intervals[nIntervals] = gap;
nIntervals++;
}
lastBeat = sampleNo;
lowest = 0;
}
}
}
}
prevSmooth = smooth;
sampleNo++;
}

// Gives heart rate in beats per minute and SpO2 in percent.
// A value of -1 means "could not work it out".
void Pulse_Result(int *bpm, int *spo2)
{
int32_t sorted[MAX_INTERVALS];
int32_t temp;
int32_t median;
int32_t b;
int32_t s;
uint64_t r1000;
int64_t n;
int64_t varRed;
int64_t varIr;
uint32_t rmsRed;
uint32_t rmsIr;
int i;
int j;

*bpm = -1;
*spo2 = -1;

// ---- heart rate: sort the beat-to-beat times and take the middle one ----
if (nIntervals >= 3)
{
for (i = 0; i < nIntervals; i++)
{
sorted[i] = intervals[i];
}
for (i = 1; i < nIntervals; i++) // simple insertion sort
{
temp = sorted[i];
j = i - 1;
while (j >= 0 && sorted[j] > temp)
{
sorted[j + 1] = sorted[j];
j--;
}
sorted[j + 1] = temp;
}
median = sorted[nIntervals / 2];
b = (60 * SAMPLE_RATE + median / 2) / median; // 1500 / samples-per-beat
if (b >= 40 && b <= 180)
{
*bpm = (int)b;
}
}

// ---- oxygen: ratio of ratios (only trusted when a pulse was found) ----
// "wobble size" = square root of the average of (wobble x wobble)
// after taking away any steady drift (this is the "variance")
if (*bpm > 0 && usedSamples > 0)
{
n = (int64_t)usedSamples;
varRed = ((int64_t)sumRed2 - (sumRed * sumRed) / n) / n;
varIr = ((int64_t)sumIr2 - (sumIr * sumIr) / n) / n;
if (varRed < 1) { varRed = 1; }
if (varIr < 1) { varIr = 1; }
rmsRed = ISqrt((uint64_t)varRed * 100); // wobble size x 10
rmsIr = ISqrt((uint64_t)varIr * 100);
if (rmsIr > 0 && sumDcRed > 0)
{
r1000 = ((uint64_t)rmsRed * sumDcIr * 1000) / ((uint64_t)rmsIr * sumDcRed);
lastR1000 = (uint32_t)r1000;
if (r1000 < 3000) // R above 3 is nonsense
{
s = 110 - (int32_t)((25 * r1000) / 1000);
if (s > 100)
{
s = 100;
}
if (s >= 70)
{
*spo2 = (int)s;
}
}
}
}
}

// ---------------------------------------------------------------------------
// MAX30102 chip talking (I2C2, the same two wires as the MLX90614)
// ---------------------------------------------------------------------------
#define MAX_ADDR 0x57 // house number of the MAX30102
#define MAX_REG_WRPTR 0x04 // where the chip WRITES the next sample
#define MAX_REG_RDPTR 0x06 // where we READ the next sample
#define MAX_REG_FIFO 0x07 // the "mailbox" holding the samples
#define MAX_REG_FIFOCFG 0x08
#define MAX_REG_MODE 0x09
#define MAX_REG_SPO2CFG 0x0A
#define MAX_REG_LED_RED 0x0C
#define MAX_REG_LED_IR 0x0D
#define MAX_REG_PARTID 0xFF // always reads 0x15 on a real MAX30102
#define LED_AMP 0x24 // LED brightness (0x24 = 7 mA). IR numbers too big (>250000)? go lower. Too small (<30000)? go higher.
#define FINGER_MIN_IR 30000 // IR number above this = a finger is on the sensor
#define FINGER_WAIT_MS 10000 // wait this long for a finger
#ifndef PRINT_EVERY
#define PRINT_EVERY 1 // print every sample (25 per second)
#endif

// Write ONE byte into a chip register. Returns 1 if OK, 0 if the chip did not answer.
int I2C2_WriteReg(uint8_t addr, uint8_t reg, uint8_t value)
{
while (I2C2_MCS_R & 0x40)
{
} // wait until the wires are free
I2C2_MSA_R = (addr << 1) | 0; // house number + "I want to WRITE"
I2C2_MDR_R = reg; // first byte = which register
I2C2_MCS_R = 0x03; // START + send
while (I2C2_MCS_R & 0x01)
{
}
if (I2C2_MCS_R & 0x0E)
{
I2C2_MCS_R = 0x04; // STOP
return 0;
}
I2C2_MDR_R = value; // second byte = the value
I2C2_MCS_R = 0x05; // send + STOP
while (I2C2_MCS_R & 0x01)
{
}
if (I2C2_MCS_R & 0x0E)
{
return 0;
}
return 1;
}

// Read n bytes starting at a chip register. Returns 1 if OK, 0 if it failed.
int I2C2_ReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, int n)
{
int i;

while (I2C2_MCS_R & 0x40)
{
}
I2C2_MSA_R = (addr << 1) | 0;
I2C2_MDR_R = reg; // "I want register number reg"
I2C2_MCS_R = 0x03; // START + send (no STOP yet)
while (I2C2_MCS_R & 0x01)
{
}
if (I2C2_MCS_R & 0x0E)
{
I2C2_MCS_R = 0x04;
return 0;
}

I2C2_MSA_R = (addr << 1) | 1; // now "I want to READ"
for (i = 0; i < n; i++)
{
if (n == 1)
{
I2C2_MCS_R = 0x07; // repeated START + receive + STOP
}
else if (i == 0)
{
I2C2_MCS_R = 0x0B; // repeated START + receive + ACK
}
else if (i == n - 1)
{
I2C2_MCS_R = 0x05; // receive the last byte + STOP
}
else
{
I2C2_MCS_R = 0x09; // receive + ACK
}
while (I2C2_MCS_R & 0x01)
{
}
if (I2C2_MCS_R & 0x0E)
{
I2C2_MCS_R = 0x04;
return 0;
}
buf[i] = I2C2_MDR_R;
}
return 1;
}

// Set the chip up. Returns 1 if the MAX30102 answered, 0 if not found.
int MAX30102_Init(void)
{
uint8_t id;

Delay_ms(100); // give the chip time to wake up after power-on
id = 0;
if (I2C2_ReadRegs(MAX_ADDR, MAX_REG_PARTID, &id, 1) == 0)
{
UART0_Str(" MAX30102: the chip did not answer at 0x57 (wires? pull-ups?)\r\n");
return 0;
}
if (id != 0x15)
{
UART0_Str(" MAX30102: wrong ID number = ");
UART0_Int(id);
UART0_Str(" (should be 21)\r\n");
return 0;
}
I2C2_WriteReg(MAX_ADDR, MAX_REG_MODE, 0x40); // reset the chip
Delay_ms(50);
I2C2_WriteReg(MAX_ADDR, MAX_REG_FIFOCFG, 0x5F); // average 4 samples, roll over
I2C2_WriteReg(MAX_ADDR, MAX_REG_SPO2CFG, 0x27); // 100 samples/s, 411 us pulses, 4096 nA range
I2C2_WriteReg(MAX_ADDR, MAX_REG_LED_RED, LED_AMP);
I2C2_WriteReg(MAX_ADDR, MAX_REG_LED_IR, LED_AMP);
I2C2_WriteReg(MAX_ADDR, MAX_REG_MODE, 0x83); // SpO2 mode (red+IR), but asleep
return 1;
}

// Take one sample out of the chip's mailbox. Returns 1 if there was one, 0 if empty.
int MAX30102_GetSample(int32_t *red, int32_t *ir)
{
uint8_t wr;
uint8_t rd;
uint8_t d[6];

if (I2C2_ReadRegs(MAX_ADDR, MAX_REG_WRPTR, &wr, 1) == 0)
{
return 0;
}
if (I2C2_ReadRegs(MAX_ADDR, MAX_REG_RDPTR, &rd, 1) == 0)
{
return 0;
}
if (((wr - rd) & 0x1F) == 0) // write pointer = read pointer: empty
{
return 0;
}
if (I2C2_ReadRegs(MAX_ADDR, MAX_REG_FIFO, d, 6) == 0)
{
return 0;
}
*red = (((int32_t)d[0] << 16) | ((int32_t)d[1] << 8) | d[2]) & 0x3FFFF; // 18 bits
*ir = (((int32_t)d[3] << 16) | ((int32_t)d[4] << 8) | d[5]) & 0x3FFFF;
return 1;
}

// Wake the chip, wait for a finger, measure for 15 seconds, put the chip to sleep.
// Returns 0 = no finger came, 1 = measured (bpm / spo2 may still be -1 if the
// signal was too poor).
int MAX30102_Measure(int *bpm, int *spo2)
{
int32_t red;
int32_t ir;
uint32_t waited;
uint32_t guard;
uint32_t fingerCount;
uint32_t lost;
int32_t got;

*bpm = -1;
*spo2 = -1;

I2C2_WriteReg(MAX_ADDR, 0x04, 0); // empty the mailbox
I2C2_WriteReg(MAX_ADDR, 0x05, 0);
I2C2_WriteReg(MAX_ADDR, 0x06, 0);
I2C2_WriteReg(MAX_ADDR, MAX_REG_MODE, 0x03); // wake up (LEDs ON)

// ---- wait for a finger: 10 good samples in a row ----
waited = 0;
fingerCount = 0;
while (fingerCount < 10 && waited < FINGER_WAIT_MS)
{
    if (MAX30102_GetSample(&red, &ir) == 1)
    {
        if (ir > FINGER_MIN_IR) fingerCount++;
        else fingerCount = 0;
        if ((waited % 1000) < 40)
        {
            UART0_Str("Finger check IR="); UART0_Int(ir);
            UART0_Str(" RED="); UART0_Int(red); UART0_Str("\r\n");
        }
    }
    Delay_ms(10);
    waited += 10;
}
if (fingerCount < 10)
{
I2C2_WriteReg(MAX_ADDR, MAX_REG_MODE, 0x83); // back to sleep
UART0_Str(" No finger found\r\n");
return 0;
}

// ---- finger found: measure ----
OLED_Clear();
OLED_Line(2, "Measuring pulse...");
OLED_Line(4, "Keep finger still");
UART0_Str(" Finger found. Measuring 15 seconds...\r\n");

Pulse_Reset();
got = 0;
lost = 0;
guard = 0;
while (got < MEASURE_SAMPLES && guard < 3000)
{
if (MAX30102_GetSample(&red, &ir) == 1)
{
Pulse_Add(red, ir);
if (ir < FINGER_MIN_IR)
{
lost++;
}
got++;
if ((got % PRINT_EVERY) == 0) // print the raw numbers now and then
{
UART0_Str(" IR = ");
UART0_Int(ir);
UART0_Str(" RED = ");
UART0_Int(red);
UART0_Str("\r\n");
}
}
else
{
Delay_ms(10);
guard++;
}
}
I2C2_WriteReg(MAX_ADDR, MAX_REG_MODE, 0x83); // back to sleep, LEDs OFF

if (got < MEASURE_SAMPLES || lost > (uint32_t)(got / 4))
{
UART0_Str(" Finger moved or signal lost\r\n");
UART0_Str("Samples collected: "); UART0_Int(got);
UART0_Str(" Lost: "); UART0_Int((int32_t)lost); UART0_Str("\r\n");
return 1; // measured, but bpm / spo2 stay -1
}
Pulse_Result(bpm, spo2);
UART0_Str(" (beats found: ");
UART0_Int(nIntervals);
UART0_Str(", R x 1000 = ");
UART0_Int((int32_t)lastR1000);
UART0_Str(")\r\n");
return 1;
}

// Turn "Pulse: ", 72, " bpm" into the text "Pulse: 72 bpm". value < 0 gives "--".
void Reading_ToText(char *buf, const char *prefix, int value, const char *suffix)
{
int n = 0;

while (*prefix)
{
buf[n++] = *prefix++;
}
if (value < 0)
{
buf[n++] = '-';
buf[n++] = '-';
}
else
{
if (value >= 100)
{
buf[n++] = '0' + (value / 100);
}
if (value >= 10)
{
buf[n++] = '0' + ((value / 10) % 10);
}
buf[n++] = '0' + (value % 10);
while (*suffix)
{
buf[n++] = *suffix++;
}
}
buf[n] = 0;
}

// ---------------------------------------------------------------------------
// TABLE-EDGE SENSORS (2 IR modules under the robot, pointing down at the table)
// Left IR OUT -> PF4 Right IR OUT -> PF0
// VCC -> 3V3 (3.3 V, not 5 V) GND -> GND
// Most modules: table below = output LOW (little LED ON)
// no table = output HIGH (edge!) -> EDGE_IS_HIGH = 1
// ---------------------------------------------------------------------------
void Edge_Init(void)
{
SYSCTL_RCGCGPIO_R |= 0x20; // clock of Port F (already on)
while ((SYSCTL_PRGPIO_R & 0x20) == 0)
{
}
GPIO_PORTF_LOCK_R = 0x4C4F434B; // PF0 is locked (NMI pin), unlock it
GPIO_PORTF_CR_R |= 0x11; // allow changes to PF0 and PF4
GPIO_PORTF_DIR_R &= ~0x11; // PF0, PF4 = inputs
GPIO_PORTF_DEN_R |= 0x11; // make them digital
GPIO_PORTF_PUR_R |= 0x11; // weak pull-up inside (keeps a loose wire HIGH)
}

// returns 1 if any sensor sees "no table", 0 if both see the table
int Edge_Raw(void)
{
uint32_t pins = GPIO_PORTF_DATA_R & EDGE_MASK; // only the pins we use
if (USE_EDGE_SENSORS == 0)
{
return 0; // edge sensors switched off: never an edge
}
if (EDGE_IS_HIGH == 1)
{
if (pins != 0) // at least one pin HIGH
{
return 1;
}
return 0;
}
if (pins != EDGE_MASK) // at least one used pin LOW
{
return 1;
}
return 0;
}

// the same, but must be seen twice (2 ms apart) so a glitch does not trigger it
int Edge_Detected(void)
{
if (Edge_Raw() == 0)
{
return 0;
}
Delay_ms(2);
return Edge_Raw();
}

// If a sensor sees "no table" (robot lifted, sensor unplugged, sensor too high),
// do NOT drive: wait here until both sensors see the table again.
void Edge_WaitForTable(void)
{
if (Edge_Raw() == 0)
{
return;
}
Motor_Stop();
UART0_Str("IR sensors see NO table. Put the robot on a table (sensors 1-2 cm above it).\r\n");
OLED_Clear();
OLED_Line(2, "No table below!");
OLED_Line(4, "Put me on a table");
while (Edge_Raw() == 1)
{
Delay_ms(100);
}
Delay_ms(500);
OLED_Clear();
OLED_Line(3, "Moving forward");
}

// Stop, tell the patient, spin right for TURN_TIME_MS, then continue.
void Edge_Turn(void)
{
Motor_Stop();
UART0_Str("EDGE! LEFT pin = ");
UART0_Int((GPIO_PORTF_DATA_R >> 4) & 1);
UART0_Str(" RIGHT pin = ");
UART0_Int(GPIO_PORTF_DATA_R & 1);
UART0_Str(" (1 = HIGH, 0 = LOW). Stopping and turning right...\r\n");
OLED_Clear();
OLED_Line(3, "Edge! Turning...");
Delay_ms(200); // let the rover come to a full stop
Motor_Speed(TURN_SPEED);
Motor_SpinRight();
Delay_ms(TURN_TIME_MS);
Motor_Stop();
Delay_ms(300);
Motor_Speed(DRIVE_SPEED);
OLED_Clear();
OLED_Line(3, "Moving forward");
Edge_WaitForTable(); // still no table after the turn? then do not drive
}

// ---------------------------------------------------------------------------
// SANITIZER SERVO: PD1, software PWM (50 Hz), using existing SysTick delays.
// Actual MG90S wiring: yellow = PD1, reddish-orange = external 5 V, brown = common GND.
// IMPORTANT: isolate PD1 from PB7 (LaunchPad R10) if PB7 is connected to
// EduARM circuitry. Check the board before connecting the servo.
// ---------------------------------------------------------------------------
#define SERVO_REST_US       1000u
#define SERVO_DISPENSE_US   2000u
#define SERVO_HOLD_MS       1000u

void Servo_Init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x08;
    while ((SYSCTL_PRGPIO_R & 0x08) == 0) {}
    GPIO_PORTD_AFSEL_R &= ~0x02;
    GPIO_PORTD_AMSEL_R &= ~0x02;
    GPIO_PORTD_PCTL_R &= ~0x000000F0;
    GPIO_PORTD_DATA_R &= ~0x02;
    GPIO_PORTD_DIR_R |= 0x02;
    GPIO_PORTD_DEN_R |= 0x02;
}

void Servo_Position(uint32_t pulseUs, uint32_t durationMs)
{
    uint32_t frames = durationMs / 20u;
    while (frames > 0u)
    {
        GPIO_PORTD_DATA_R |= 0x02;
        Delay_us(pulseUs);
        GPIO_PORTD_DATA_R &= ~0x02;
        Delay_us(20000u - pulseUs);
        frames--;
    }
}

void Sanitizer_Ask(void)
{
    char key;
    OLED_Clear();
    OLED_Line(2, "Do you need");
    OLED_Line(3, "sanitizer?");
    OLED_Line(6, "Press Y or N");
    Key_Flush();
    do
    {
        key = Key_Wait(ANSWER_TIMEOUT);
    } while (key != 0 && key != 'Y' && key != 'N');

    if (key == 'Y')
    {
        OLED_Clear();
        OLED_Line(2, "Dispensing");
        OLED_Line(3, "sanitizer...");
        /*Servo_Position(SERVO_REST_US, 500u);
        Servo_Position(SERVO_DISPENSE_US, SERVO_HOLD_MS);
        Servo_Position(SERVO_REST_US, 1000u);*/
        Servo_Position(1000u, 160u);   // Rotate down
        Servo_Position(1500u, 1000u);  // Stop for 1 second
        Servo_Position(2000u, 160u);   // Rotate back
        Servo_Position(1500u, 500u);   // Stop
        OLED_Clear();
        OLED_Line(3, "Thank you!");
        Delay_ms(1000);
    }
}


// Console-only screening report. Prototype thresholds, not clinical diagnosis.
#define ALERT_SPO2_LOW 92
#define ALERT_SPO2_REVIEW 94
#define ALERT_PULSE_LOW 50
#define ALERT_PULSE_HIGH 120
#define ALERT_TEMP_HIGH 3900

void Patient_ConsoleReport(char *regNum, char *answer, int finished,
                           int32_t temperature, int bpm, int spo2)
{
    int q, j, urgent = 0, review = 0, missing = 0;
    UART0_Str("\r\n========== TIVA-MED PATIENT REPORT ==========\r\n");
    UART0_Str("Registration number: ");
    UART0_Str(regNum[0] ? regNum : "Not entered");
    UART0_Str("\r\n\r\nQUESTIONNAIRE\r\n");
    for (q = 0; q < 7; q++)
    {
        UART0_Str("Q"); UART0_Int(q + 1); UART0_Str(". ");
        for (j = 0; j < 3; j++)
        {
            if (qLines[q][j][0])
            {
                if (j) UART0_Char(' ');
                UART0_Str((char *)qLines[q][j]);
            }
        }
        UART0_Str("\r\nAnswer: ");
        if (answer[q] == 'Y') UART0_Str("Yes");
        else if (answer[q] == 'N') UART0_Str("No");
        else if (answer[q] >= '0' && answer[q] <= '9')
        {
            UART0_Char(answer[q]);
            if (q == 1) UART0_Str(" hours");
            if (q == 2 || q == 6) UART0_Str(" / 9");
        }
        else UART0_Str("Not answered");
        UART0_Str("\r\n");
    }
    UART0_Str("\r\nFINAL SENSOR READINGS\r\n");
    UART0_Str("Hand/object temperature: "); UART0_Temp(temperature); UART0_Str(" C\r\n");
    UART0_Str("Pulse: ");
    if (bpm > 0) { UART0_Int(bpm); UART0_Str(" bpm\r\n"); }
    else { UART0_Str("Unavailable\r\n"); missing = 1; }
    UART0_Str("SpO2: ");
    if (spo2 > 0) { UART0_Int(spo2); UART0_Str(" %\r\n"); }
    else { UART0_Str("Unavailable\r\n"); missing = 1; }
    UART0_Str("\r\nSCREENING FLAGS (prototype)\r\n");
    if (spo2 > 0 && spo2 <= ALERT_SPO2_LOW)
    { UART0_Str("- Low estimated oxygen saturation.\r\n"); urgent = 1; }
    else if (spo2 > 0 && spo2 <= ALERT_SPO2_REVIEW)
    { UART0_Str("- Borderline estimated oxygen saturation.\r\n"); review = 1; }
    if (temperature >= ALERT_TEMP_HIGH)
    { UART0_Str("- Very high hand temperature; confirm body temperature.\r\n"); review = 1; }
    else if (temperature >= FEVER_LIMIT)
    { UART0_Str("- Elevated hand temperature; confirm body temperature.\r\n"); review = 1; }
    if (bpm > 0 && (bpm < ALERT_PULSE_LOW || bpm > ALERT_PULSE_HIGH))
    { UART0_Str("- Unusual pulse estimate; recheck at rest.\r\n"); review = 1; }
    if (answer[0] == 'N') { UART0_Str("- Poor sleep reported.\r\n"); review = 1; }
    if (answer[1] >= '0' && answer[1] < '5') { UART0_Str("- Less than 5 hours of sleep.\r\n"); review = 1; }
    if (answer[2] >= '0' && answer[2] <= '3') { UART0_Str("- Low wellbeing score.\r\n"); review = 1; }
    if (answer[3] == 'Y') UART0_Str("- Recent exercise may affect readings.\r\n");
    if (answer[4] == 'Y') { UART0_Str("- Headache or pain reported.\r\n"); review = 1; }
    if (answer[5] == 'Y') { UART0_Str("- Dizziness or weakness reported.\r\n"); review = 1; }
    if (answer[6] >= '7' && answer[6] <= '9') { UART0_Str("- High stress score.\r\n"); review = 1; }
    if (answer[5] == 'Y' && bpm > 0 && (bpm < ALERT_PULSE_LOW || bpm > ALERT_PULSE_HIGH)) urgent = 1;
    if (!finished || missing) UART0_Str("- Incomplete data; repeat screening.\r\n");
    if (urgent) UART0_Str("STATUS: URGENT ALERT - seek prompt medical assessment; verify readings.\r\n");
    else if (review) UART0_Str("STATUS: WARNING - recheck and seek medical review as appropriate.\r\n");
    else if (!finished || missing) UART0_Str("STATUS: INCOMPLETE - no clearance possible.\r\n");
    else UART0_Str("STATUS: No configured alert triggered.\r\n");
    //UART0_Str("Uncalibrated prototype; not a diagnosis or emergency detector.\r\n");
    UART0_Str("Severe symptoms need emergency help regardless of readings.\r\n");
    UART0_Str("=============================================\r\n\r\n");
}

int main(void)
{
uint32_t distance; // in hundredths of a cm
uint16_t rawObject;
uint16_t rawAmbient;
int32_t object; // in hundredths of a degree C
int32_t ambient;
int32_t maxObject; // highest object reading of the 8 seconds
int32_t ambientAtMax; // room temperature at that moment
uint32_t closeCount; // how many "something is close" in a row
uint32_t clearCount; // how many "nothing is close" in a row
uint32_t t;
uint32_t tries;
uint32_t msgFrames; // loops since "Moving forward" was shown
char text[16];
char regNum[REG_DIGITS + 1];
char answer[7];
int finished;
int i;
int maxOk; // 1 = MAX30102 was found
int oxOk;
int bpm;
int spo2;
char text2[24];

UART0_Init();
I2C2_Init();
SysTick_Init();
HCSR04_Init();
Motor_Init();
Servo_Init();
//Servo_Position(SERVO_REST_US, 500u);
Edge_Init();
OLED_PinsInit();
OLED_Init();
Keypad_Init();
maxOk = MAX30102_Init();
if (maxOk == 0)
{
maxOk = MAX30102_Init(); // try again, the first try sometimes fails
}
if (maxOk == 0)
{
maxOk = MAX30102_Init();
}
if (maxOk == 1)
{
UART0_Str("MAX30102 found.\r\n");
}
else
{
UART0_Str("MAX30102 NOT found - pulse and SpO2 will be skipped.\r\n");
}

OLED_Clear();
OLED_Line(3, "Starting...");
UART0_Str("Patient-stop + OLED test. Starting in 5 seconds...\r\n");
Delay_ms(5000);

UART0_Str("IR sensors: ");
if (Edge_Raw() == 1)
{
UART0_Str("NO table seen (LEFT PF4 = ");
UART0_Int((GPIO_PORTF_DATA_R >> 4) & 1);
UART0_Str(", RIGHT PF0 = ");
UART0_Int(GPIO_PORTF_DATA_R & 1);
UART0_Str(")\r\n");
}
else
{
UART0_Str("table seen, OK\r\n");
}
Motor_Speed(DRIVE_SPEED);
seed ^= NVIC_ST_CURRENT_R; // make the random numbers different every start
OLED_Clear();
OLED_Line(3, "Moving forward");
Edge_WaitForTable();
msgFrames = 0;

while (1)
{
// ------------------------------------------------------------
// PART 1: drive forward until something is closer than 30 cm
// ------------------------------------------------------------
UART0_Str("Driving...\r\n");
Motor_Forward();
closeCount = 0;

while (closeCount < 2) // 2 in a row = not just a random glitch
{
if (Edge_Detected() == 1) // table edge? turn around first
{
Edge_Turn();
msgFrames = 0;
closeCount = 0;
Motor_Forward();
}
distance = HCSR04_Read();
if (distance != 0xFFFFFFFF && distance < STOP_DISTANCE)
{
closeCount++;
}
else
{
closeCount = 0;
}
if (msgFrames < MSG_FRAMES)
{
msgFrames++; // first show the words "Moving forward"
Delay_ms(60); // (the HC-SR04 likes a pause between shouts)
}
else
{
Eyes_Frame(); // then show the eyes (this takes time too)
}
}

Motor_Stop();
UART0_Str("Object found at ");
UART0_Temp((int32_t)distance);
UART0_Str(" cm. Stopped. Measuring for 8 seconds.\r\n");

// ------------------------------------------------------------
// PART 2: greet, then wait 8 seconds measuring temperature
// ------------------------------------------------------------
OLED_Clear();
OLED_Line(1, "Hello How are you");
OLED_Line(3, "Please put your hand");
OLED_Line(4, "in front of the");
OLED_Line(5, "temperature sensor");

maxObject = -100000; // lower than any real temperature
ambientAtMax = 0;
for (t = 0; t < WAIT_READINGS; t++)
{
rawObject = MLX_ReadRaw(MLX_CMD_TOBJ);
rawAmbient = MLX_ReadRaw(MLX_CMD_TA);
if (rawObject != 0xFFFF && rawAmbient != 0xFFFF)
{
object = ((int32_t)rawObject * 2) - 27315;
ambient = ((int32_t)rawAmbient * 2) - 27315;
UART0_Str(" Object = ");
UART0_Temp(object);
UART0_Str(" C Ambient = ");
UART0_Temp(ambient);
UART0_Str(" C\r\n");
if (object > maxObject)
{
maxObject = object;
ambientAtMax = ambient;
}
}
else
{
UART0_Str(" Temp sensor error\r\n");
}
Delay_ms(500);
}

// ------------------------------------------------------------
// PART 3: a person (warm hand) or just an object?
// ------------------------------------------------------------
if (maxObject != -100000 && (maxObject - ambientAtMax) >= DETECT_DIFF)
{
// ---- a person: oximeter first, then the questions on the OLED ----
UART0_Str("RESULT: patient detected, temperature = ");
UART0_Temp(maxObject);
if (maxObject >= FEVER_LIMIT)
{
UART0_Str(" C -> HIGH TEMPERATURE (100 F or more)\r\n");
}
else
{
UART0_Str(" C -> normal\r\n");
}

// ---- pulse and oxygen: ask for a finger on the MAX30102 ----
bpm = -1;
spo2 = -1;
oxOk = 0;
if (maxOk == 0)
{
maxOk = MAX30102_Init(); // last chance: try to find the chip now
}
if (maxOk == 1)
{
OLED_Clear();
OLED_Line(1, "Now place a finger");
OLED_Line(3, "on the red light");
UART0_Str("Waiting for a finger on the MAX30102...\r\n");
oxOk = MAX30102_Measure(&bpm, &spo2);
if (oxOk == 0)
{
UART0_Str("No finger placed - pulse and SpO2 skipped\r\n");
}
}

UART0_Str("Asking the questions...\r\n");
for (i = 0; i <= REG_DIGITS; i++) regNum[i] = 0;
for (i = 0; i < 7; i++) answer[i] = 0;
finished = Questionnaire(regNum, answer);

// ---- show the results for 5 seconds ----
OLED_Clear();
if (finished == 1)
{
OLED_Line(0, "Thank you!");
}
else
{
OLED_Line(0, "No answer received");
}
Temp_ToText(maxObject, text);
OLED_Line(2, "Patients temperature:");
OLED_Line(3, text);
Reading_ToText(text2, "Pulse: ", bpm, " bpm");
OLED_Line(5, text2);
Reading_ToText(text2, "SpO2: ", spo2, " %");
OLED_Line(6, text2);

if (finished == 1)
{
UART0_Str("RECORD,");
UART0_Str(regNum);
for (i = 0; i < 7; i++)
{
UART0_Char(',');
UART0_Char(answer[i]);
}
UART0_Char(',');
UART0_Temp(maxObject);
UART0_Char(',');
UART0_Int(bpm);
UART0_Char(',');
UART0_Int(spo2);
UART0_Str("\r\n");
}
else
{
UART0_Str("Questionnaire not finished (timeout)\r\n");
}
Delay_ms(5000); // leave all the readings on the screen
Patient_ConsoleReport(regNum, answer, finished, maxObject, bpm, spo2);
Sanitizer_Ask(); // offer sanitizer before moving on
}
else
{
// ---- just an object: no questions ----
OLED_Clear();
OLED_Line(3, "No hand detected");
UART0_Str("RESULT: no hand detected\r\n");
Delay_ms(2000);
}

// ------------------------------------------------------------
// PART 4: drive on until the object has been passed
// (otherwise we would stop at the same one again)
// ------------------------------------------------------------
OLED_Clear();
OLED_Line(3, "Moving forward");
UART0_Str("Moving on...\r\n");
msgFrames = 0;
Motor_Forward();
clearCount = 0;
tries = 0;

while (clearCount < 2 && tries < 150) // 150 tries = about 6-9 s limit
{
if (Edge_Detected() == 1) // table edge? turn around, then start driving again
{
Edge_Turn();
msgFrames = 0;
clearCount = 2; // leave this loop; PART 1 drives on
break;
}
distance = HCSR04_Read();
if (distance == 0xFFFFFFFF || distance >= STOP_DISTANCE)
{
clearCount++;
}
else
{
clearCount = 0;
}
tries++;
if (msgFrames < MSG_FRAMES)
{
msgFrames++;
Delay_ms(60);
}
else
{
Eyes_Frame();
}
}
}
}
