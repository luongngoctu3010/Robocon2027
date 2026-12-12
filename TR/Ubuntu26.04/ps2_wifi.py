#!/usr/bin/env python3
"""Read a PS2-compatible USB joystick and send TR control packets to the ESP32."""

import socket
import sys
import time


# Keep these values aligned with TR/ESP32/ESP32.ino.
ESP32_IP = "192.168.1.100"
ESP32_PORT = 5000

SEND_HZ = 50
SEND_PERIOD = 1.0 / SEND_HZ
DEADZONE = 0.08

AXIS_LX = 0
AXIS_LY = 1
AXIS_RX = 2
AXIS_RY = 3
REQUIRED_AXES = 4
REQUIRED_BUTTONS = 8
STOP_PACKET = b"128,128,128,128,0\n"


def apply_deadzone(value):
    if abs(value) < DEADZONE:
        return 0.0
    sign = 1.0 if value > 0 else -1.0
    return sign * (abs(value) - DEADZONE) / (1.0 - DEADZONE)


def axis_to_255(value):
    normalized = apply_deadzone(value)
    return max(0, min(255, round((normalized + 1.0) * 127.5)))


def read_button_mask(joystick):
    mask = 0
    for index in range(min(32, joystick.get_numbuttons())):
        if joystick.get_button(index):
            mask |= 1 << index
    return mask


def send_stop(sock):
    # Repeated stop datagrams cover a single dropped UDP packet.
    for _ in range(3):
        try:
            sock.sendto(STOP_PACKET, (ESP32_IP, ESP32_PORT))
        except OSError as error:
            print(f"Could not send stop packet: {error}", file=sys.stderr)
            break
        time.sleep(0.02)


def main():
    try:
        import pygame
    except ImportError:
        print("Missing pygame. Install it with: python3 -m pip install pygame", file=sys.stderr)
        return 1

    pygame.init()
    pygame.joystick.init()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    joystick = None

    try:
        joystick_count = pygame.joystick.get_count()
        if joystick_count == 0:
            print("No joystick detected. Check USB/Bluetooth and /dev/input/js*.", file=sys.stderr)
            return 1

        joystick = pygame.joystick.Joystick(0)
        joystick.init()
        if joystick.get_numaxes() < REQUIRED_AXES:
            print(
                f"{joystick.get_name()} exposes {joystick.get_numaxes()} axes; "
                f"at least {REQUIRED_AXES} are required.",
                file=sys.stderr,
            )
            return 1
        if joystick.get_numbuttons() < REQUIRED_BUTTONS:
            print(
                f"{joystick.get_name()} exposes {joystick.get_numbuttons()} buttons; "
                f"at least {REQUIRED_BUTTONS} are required for the TR valve controls.",
                file=sys.stderr,
            )
            return 1

        print(f"Controller: {joystick.get_name()}")
        print(f"Sending {SEND_HZ} Hz UDP control to {ESP32_IP}:{ESP32_PORT}")
        print("Valve button masks: 1/2 upper, 8/16 middle, 64/128 lower (grip/release)")
        print("Connect the MiniPC to the TR-ROBOCON-2027 Wi-Fi network. Press Ctrl+C to stop.")

        next_tick = time.monotonic()
        last_packet = None

        while True:
            events = pygame.event.get()
            if any(
                event.type == pygame.QUIT
                or event.type == pygame.JOYDEVICEREMOVED
                for event in events
            ):
                print("Controller disconnected or quit event received.", file=sys.stderr)
                return 1

            if not joystick.get_init():
                print("Controller disconnected.", file=sys.stderr)
                return 1

            axes = [
                axis_to_255(joystick.get_axis(index))
                for index in (AXIS_LX, AXIS_LY, AXIS_RX, AXIS_RY)
            ]
            button_mask = read_button_mask(joystick)
            packet = f"{axes[0]},{axes[1]},{axes[2]},{axes[3]},{button_mask}\n"
            sock.sendto(packet.encode("ascii"), (ESP32_IP, ESP32_PORT))

            if packet != last_packet:
                print(f"PS2: {packet.strip()}")
                last_packet = packet

            next_tick += SEND_PERIOD
            remaining = next_tick - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            else:
                # Do not accumulate timing drift after a delayed frame.
                next_tick = time.monotonic()

    except KeyboardInterrupt:
        print("\nStopping TR control.")
        return 0
    except (OSError, RuntimeError) as error:
        print(f"TR controller error: {error}", file=sys.stderr)
        return 1
    finally:
        send_stop(sock)
        if joystick is not None:
            joystick.quit()
        pygame.quit()
        sock.close()


if __name__ == "__main__":
    raise SystemExit(main())
