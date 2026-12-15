#!/usr/bin/env python3
"""Read a USB/Bluetooth joystick and send TR control packets to the ESP32."""

import argparse
import os
import socket
import sys
import time

# Must match TR_ESP32.ino.
ESP32_IP = "192.168.1.100"
ESP32_PORT = 5000

SEND_HZ = 50
SEND_PERIOD = 1.0 / SEND_HZ
DEADZONE = 0.08

# Default PS2-compatible controller axis order. Confirm with jstest/evtest
# if your USB adapter exposes a different order.
AXIS_LX = 0
AXIS_LY = 1
AXIS_RX = 2
AXIS_RY = 3
REQUIRED_AXES = 4
REQUIRED_BUTTONS = 8

STOP_PACKET = b"127,127,127,127,0\n"


def apply_deadzone(value):
    value = max(-1.0, min(1.0, float(value)))
    if abs(value) < DEADZONE:
        return 0.0
    sign = 1.0 if value > 0 else -1.0
    return sign * (abs(value) - DEADZONE) / (1.0 - DEADZONE)


def axis_to_255(value):
    normalized = apply_deadzone(value)
    if normalized >= 0.0:
        return max(127, min(255, 127 + round(normalized * 128.0)))
    return max(0, min(127, 127 + round(normalized * 127.0)))


# Pygame button indexes -> fifth UDP field bit values.
# Adjust these indexes if your PS2 USB adapter reports a different order.
BUTTON_UPPER_GRIP_INDEX = 0
BUTTON_UPPER_RELEASE_INDEX = 1
BUTTON_MIDDLE_GRIP_INDEX = 3
BUTTON_MIDDLE_RELEASE_INDEX = 4
BUTTON_LOWER_GRIP_INDEX = 6
BUTTON_LOWER_RELEASE_INDEX = 7

BUTTON_UPPER_GRIP = 1
BUTTON_UPPER_RELEASE = 2
BUTTON_MIDDLE_GRIP = 8
BUTTON_MIDDLE_RELEASE = 16
BUTTON_LOWER_GRIP = 64
BUTTON_LOWER_RELEASE = 128

VALVE_BUTTON_MAP = (
    (BUTTON_UPPER_GRIP_INDEX, BUTTON_UPPER_GRIP),
    (BUTTON_UPPER_RELEASE_INDEX, BUTTON_UPPER_RELEASE),
    (BUTTON_MIDDLE_GRIP_INDEX, BUTTON_MIDDLE_GRIP),
    (BUTTON_MIDDLE_RELEASE_INDEX, BUTTON_MIDDLE_RELEASE),
    (BUTTON_LOWER_GRIP_INDEX, BUTTON_LOWER_GRIP),
    (BUTTON_LOWER_RELEASE_INDEX, BUTTON_LOWER_RELEASE),
)


def read_button_mask(joystick):
    """Build the fifth UDP field from the six configured valve buttons."""
    mask = 0
    for button_index, command_mask in VALVE_BUTTON_MAP:
        if button_index < joystick.get_numbuttons() and joystick.get_button(button_index):
            mask |= command_mask
    return mask


def send_stop(sock, target_ip=ESP32_IP):
    # Repeated stop packets make a single dropped UDP datagram less relevant.
    for _ in range(3):
        try:
            sock.sendto(STOP_PACKET, (target_ip, ESP32_PORT))
        except OSError as error:
            print(f"Could not send stop packet: {error}", file=sys.stderr)
            break
        time.sleep(0.02)


def print_linux_diagnostics():
    print("No joystick detected by pygame.", file=sys.stderr)
    print("Linux input devices:", file=sys.stderr)
    try:
        entries = sorted(
            name for name in os.listdir("/dev/input")
            if name.startswith(("js", "event"))
        )
        if entries:
            for name in entries:
                print(f"  /dev/input/{name}", file=sys.stderr)
        else:
            print("  No /dev/input/js* or event* devices found.", file=sys.stderr)
    except OSError as error:
        print(f"  Cannot inspect /dev/input: {error}", file=sys.stderr)

    print(
        "Check USB/Bluetooth pairing, then run: lsusb; ls -l /dev/input; "
        "sudo evtest",
        file=sys.stderr,
    )


def parse_args():
    parser = argparse.ArgumentParser(
        description="Read a USB/Bluetooth joystick and send TR control packets to the ESP32."
    )
    parser.add_argument(
        "--index",
        type=int,
        default=0,
        help="Joystick index when an adapter exposes multiple ports (default: 0).",
    )
    parser.add_argument(
        "--ip",
        default=ESP32_IP,
        help=f"ESP32 target IP address (default: {ESP32_IP}).",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    target_ip = args.ip

    # Set SDL options before importing pygame/initializing SDL.
    os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")

    try:
        import pygame
    except ImportError:
        print(
            "Missing pygame. Install in the active Python environment with: "
            "python3 -m pip install pygame",
            file=sys.stderr,
        )
        return 1

    pygame.init()
    pygame.joystick.init()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    joystick = None

    try:
        pygame.event.pump()
        joystick_count = pygame.joystick.get_count()

        if joystick_count == 0:
            print_linux_diagnostics()
            return 1

        print(f"Detected {joystick_count} joystick(s):")
        for index in range(joystick_count):
            print(f"  [{index}] {pygame.joystick.Joystick(index).get_name()}")

        if args.index < 0 or args.index >= joystick_count:
            print(
                f"Joystick index {args.index} out of range (0..{joystick_count - 1}).",
                file=sys.stderr,
            )
            return 1

        joystick = pygame.joystick.Joystick(args.index)
        joystick.init()

        axes_count = joystick.get_numaxes()
        buttons_count = joystick.get_numbuttons()

        if axes_count < REQUIRED_AXES:
            print(
                f"{joystick.get_name()} exposes {axes_count} axes; "
                f"{REQUIRED_AXES} are required.",
                file=sys.stderr,
            )
            return 1

        if buttons_count < REQUIRED_BUTTONS:
            print(
                f"{joystick.get_name()} exposes {buttons_count} buttons; "
                f"{REQUIRED_BUTTONS} are required for the configured valve keys.",
                file=sys.stderr,
            )
            return 1

        print(f"Controller [{args.index}]: {joystick.get_name()}")
        if joystick_count > 1 and args.index == 0:
            print("Hint: if using port 2 on a Twin USB adapter, run with --index 1")
        print(f"Axes/buttons: {axes_count}/{buttons_count}")
        print(f"Sending {SEND_HZ} Hz UDP control to {target_ip}:{ESP32_PORT}")
        print("Valve buttons: 0=upper grip(1), 1=upper release(2),")
        print("               3=middle grip(8), 4=middle release(16),")
        print("               6=lower grip(64), 7=lower release(128).")
        print("Press Ctrl+C to stop. Stop packets are sent on exit.")

        next_tick = time.monotonic()
        last_packet = None
        last_send_error_time = 0.0

        while True:
            events = pygame.event.get()
            if any(
                event.type in (pygame.QUIT, pygame.JOYDEVICEREMOVED)
                for event in events
            ):
                print("Controller disconnected or quit event received.",
                      file=sys.stderr)
                return 1

            if not joystick.get_init():
                print("Controller disconnected.", file=sys.stderr)
                return 1

            axes = [
                axis_to_255(joystick.get_axis(index))
                for index in (AXIS_LX, AXIS_LY, AXIS_RX, AXIS_RY)
            ]
            button_mask = read_button_mask(joystick)

            packet = (
                f"{axes[0]},{axes[1]},{axes[2]},{axes[3]},{button_mask}\n"
            )
            try:
                sock.sendto(packet.encode("ascii"), (target_ip, ESP32_PORT))
            except OSError as error:
                now = time.monotonic()
                if now - last_send_error_time >= 2.0:
                    print(
                        f"UDP send warning ({target_ip}:{ESP32_PORT}): {error}",
                        file=sys.stderr,
                    )
                    last_send_error_time = now

            if packet != last_packet:
                print(
                    f"({axes[0]},{axes[1]},{axes[2]},{axes[3]},{button_mask})",
                    flush=True,
                )
                last_packet = packet

            next_tick += SEND_PERIOD
            remaining = next_tick - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            else:
                next_tick = time.monotonic()

    except KeyboardInterrupt:
        print("\nStopping TR control.")
        return 0
    except (OSError, RuntimeError) as error:
        print(f"TR controller error: {error}", file=sys.stderr)
        return 1
    finally:
        send_stop(sock, target_ip)
        if joystick is not None:
            joystick.quit()
        pygame.quit()
        sock.close()


if __name__ == "__main__":
    raise SystemExit(main())
