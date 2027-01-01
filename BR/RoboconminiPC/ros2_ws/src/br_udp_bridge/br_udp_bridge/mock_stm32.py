"""Local UDP v1 mock for bridge bring-up; this process never drives hardware."""
import argparse
import socket
import struct
import time

from .protocol_v1 import MessageType, Packet, decode, encode


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="127.0.0.1", help="UDP bind address (default: loopback only)")
    parser.add_argument("--port", type=int, default=5005)
    parser.add_argument("--reply-port", type=int, default=5002,
                        help="MiniPC status/ACK socket port")
    parser.add_argument("--drop-every", type=int, default=0,
                        help="drop every Nth ACK to test timeout handling")
    parser.add_argument("--reject-every", type=int, default=0,
                        help="return BUSY for every Nth command")
    parser.add_argument("--allow-remote", action="store_true",
                        help="required to bind a non-loopback interface")
    options = parser.parse_args(args)

    if options.port < 1 or options.port > 65535 or options.reply_port < 1 or options.reply_port > 65535:
        parser.error("UDP ports must be in 1..65535")
    if options.drop_every < 0 or options.reject_every < 0:
        parser.error("fault injection intervals cannot be negative")
    if options.bind not in ("127.0.0.1", "::1", "localhost") and not options.allow_remote:
        parser.error("non-loopback bind requires --allow-remote")

    sock = socket.socket(socket.AF_INET6 if ":" in options.bind else socket.AF_INET,
                         socket.SOCK_DGRAM)
    sock.bind((options.bind, options.port))
    print("[SIM] listening on %s:%d; no hardware outputs" % (options.bind, options.port), flush=True)
    command_count = 0
    response_sequence = 0
    try:
        while True:
            payload, peer = sock.recvfrom(512)
            try:
                packet = decode(payload)
            except ValueError as exc:
                print("[DROP] malformed packet from %s: %s" % (peer, exc), flush=True)
                continue
            if packet.message_type != MessageType.COMMAND:
                print("[DROP] expected COMMAND, got %s" % packet.message_type.name, flush=True)
                continue

            command_count += 1
            command_name = getattr(packet.command_id, "name", str(packet.command_id))
            if packet.command_id == 1:
                command_name = "STOP"
            elif packet.command_id == 2:
                vx, vy, wz = struct.unpack("<iii", packet.payload)
                command_name = "MOTION vx=%d vy=%d wz=%d" % (vx, vy, wz)
            elif packet.command_id == 6:
                mechanism, action, timeout_ms = struct.unpack("<BBH", packet.payload)
                command_name = "ACTUATOR channel=%d action=%d timeout_ms=%d (UNSUPPORTED; no outputs)" % (
                    mechanism, action, timeout_ms)
            print("[RX] seq=%d command=%s" % (packet.sequence, command_name), flush=True)

            if options.drop_every and command_count % options.drop_every == 0:
                print("[SIM] intentionally dropped ACK", flush=True)
                continue
            result = 4 if packet.command_id == 6 else 0  # ACK_UNSUPPORTED for unimplemented actuator hardware
            if options.reject_every and command_count % options.reject_every == 0:
                result = 1
            ack = Packet(MessageType.ACK, response_sequence, packet.command_id,
                         struct.pack("<HHI", packet.sequence, result,
                                     int(time.monotonic() * 1000) & 0xFFFFFFFF))
            response_sequence = (response_sequence + 1) & 0xFFFF
            sock.sendto(encode(ack), (peer[0], options.reply_port))
    except KeyboardInterrupt:
        print("[SIM] stopped", flush=True)
    finally:
        sock.close()


if __name__ == "__main__":
    main()
