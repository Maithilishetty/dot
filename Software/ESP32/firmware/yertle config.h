/*
* Yertle Quadruped Robot - Build configuration
*
* Everything that changes from one build of the robot to another lives here:
* comms settings, and the per-servo zero offsets.
*/
#ifndef YERTLE_CONFIG_H
#define YERTLE_CONFIG_H

// ---------------------------------------------------------------------------
// Comms
//
// Serial is always live and never waits for anything, so the robot can be
// brought up with nothing but a USB cable. WiFi is opt-in and is connected in
// the background - it never blocks the command loop.
// ---------------------------------------------------------------------------
#define YERTLE_SERIAL_BAUD 115200

#define YERTLE_ENABLE_WIFI 0  // 1 to also listen for UDP over WiFi

#define YERTLE_WIFI_SSID "dog-net"
#define YERTLE_WIFI_PASSWORD "dognet123"

#define YERTLE_USE_STATIC_IP 1
#define YERTLE_ROBOT_IP 10, 0, 0, 88  // this ESP32
#define YERTLE_HOST_IP 10, 0, 0, 13   // the PC running YertleUI
#define YERTLE_GATEWAY_IP 10, 0, 0, 1
#define YERTLE_SUBNET 255, 255, 0, 0

#define YERTLE_UDP_TX_PORT 1234   // telemetry out, to the host
#define YERTLE_UDP_RX_PORT 24321  // commands in, from the host

#define YERTLE_WIFI_RETRY_MS 15000  // how often to retry a dropped connection

// YertleUI refuses to send while it has unread serial bytes waiting, so serial
// output is reply-only by default. Turn this on for a bare terminal session.
#define YERTLE_SERIAL_STREAM_IMU 0

// ---------------------------------------------------------------------------
// Bring-up safety
// ---------------------------------------------------------------------------

// 0 leaves every servo unpowered at boot. Keep it at 0 until the offsets below
// are correct for this build - otherwise the legs snap to the default pose the
// instant the board powers up.
#define YERTLE_START_IN_DEFAULT_POSE 0

#define YERTLE_ENABLE_IMU 1

// The original firmware ran the bus at 1 MHz. That is at the very edge of what
// a PCA9685 will do and it is unreliable over dupont wire - 400 kHz is the
// standard fast-mode rate and a far better starting point for bring-up.
#define YERTLE_I2C_HZ 400000

// Servo frame rate. Every pulse width in this firmware (offsets, the clamp,
// `s` commands, `p` output, YertleUI) is in "counts at 200 Hz" - about 1.22 us
// each, 1200 = centre - whatever rate the PCA9685 actually runs at; the
// conversion happens when a channel is written. Yertle's servos ran at 200 Hz,
// but analog servos such as the MG996R oscillate violently at that rate under
// load, so dot uses the standard 50 Hz.
#define YERTLE_PWM_HZ 50

// Pulse-width clamp, in counts at 200 Hz. A wrong offset can otherwise push
// the sum negative, wrap the unsigned register and command a wild angle.
// 0 is passed through untouched - it means "no pulse".
#define YERTLE_PWM_MIN 250
#define YERTLE_PWM_MAX 2150

// Servo turning direction. Servo brands disagree on which way a longer pulse
// turns the horn. Yertle's servos turn one way; the MG996R used on dot turns
// the other, so every joint's direction flag is inverted. Set to 0 for servos
// that match the original Yertle build.
#define YERTLE_SERVO_REVERSE 1

// ---------------------------------------------------------------------------
// Servo zero offsets, in counts at 200 Hz: the pulse at which each joint sits
// at its zero angle, minus 1200.
//   theta1 (shoulder): leg hanging straight down, seen from the front
//   theta2 (femur):    upper leg straight down, seen from the side
//   theta3 (tibia):    lower leg horizontal, pointing to the front end
//
// Measured on dot 2026-11-29 with the `s` command, one servo at a time. Re-zero
// if a horn is removed or a servo replaced - see Software/README.md.
// (Yertle's original values: lf -62 9 0, rf 17 -144 0, lb -45 -88 66,
//  rb -116 -66 0.)
// ---------------------------------------------------------------------------
#define YERTLE_OFFSET_LF_THETA1 -35
#define YERTLE_OFFSET_LF_THETA2 35
#define YERTLE_OFFSET_LF_THETA3 -270

#define YERTLE_OFFSET_RF_THETA1 -35
#define YERTLE_OFFSET_RF_THETA2 50
#define YERTLE_OFFSET_RF_THETA3 180

#define YERTLE_OFFSET_LB_THETA1 40
#define YERTLE_OFFSET_LB_THETA2 105
#define YERTLE_OFFSET_LB_THETA3 -380

#define YERTLE_OFFSET_RB_THETA1 -45
#define YERTLE_OFFSET_RB_THETA2 70
#define YERTLE_OFFSET_RB_THETA3 330

#endif
