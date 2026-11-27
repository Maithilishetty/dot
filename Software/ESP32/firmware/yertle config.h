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

// Pulse-width clamp, in PCA9685 counts at YERTLE_PWM_HZ. A wrong offset can
// otherwise push the sum negative, wrap the unsigned register and command a
// wild angle. 0 is passed through untouched - it means "no pulse".
#define YERTLE_PWM_HZ 200
#define YERTLE_PWM_MIN 250
#define YERTLE_PWM_MAX 2150

// ---------------------------------------------------------------------------
// Servo zero offsets, in PCA9685 counts
//
// THESE ARE THE ORIGINAL AUTHOR'S VALUES AND WILL NOT SUIT ANOTHER BUILD.
// Re-zero them for this robot before attaching the legs - see the bring-up
// procedure in Software/README.md.
// ---------------------------------------------------------------------------
#define YERTLE_OFFSET_LF_THETA1 -62
#define YERTLE_OFFSET_LF_THETA2 9
#define YERTLE_OFFSET_LF_THETA3 0

#define YERTLE_OFFSET_RF_THETA1 17
#define YERTLE_OFFSET_RF_THETA2 -144
#define YERTLE_OFFSET_RF_THETA3 0

#define YERTLE_OFFSET_LB_THETA1 -45
#define YERTLE_OFFSET_LB_THETA2 -88
#define YERTLE_OFFSET_LB_THETA3 66

#define YERTLE_OFFSET_RB_THETA1 -116
#define YERTLE_OFFSET_RB_THETA2 -66
#define YERTLE_OFFSET_RB_THETA3 0

#endif
