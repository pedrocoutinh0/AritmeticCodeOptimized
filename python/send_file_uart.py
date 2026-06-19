#!/usr/bin/env python3
import argparse
import json
import math
import struct
import sys
import time
from pathlib import Path
from typing import Dict, Optional, Tuple

import serial

SOF = 0xA5

CMD_START = 0x01
CMD_DATA = 0x02
CMD_END_INPUT = 0x03
CMD_RUN = 0x04

CMD_ACK = 0x79
CMD_NACK = 0x1F
CMD_COMPRESSED_DATA = 0x81
CMD_END_OUTPUT = 0x82
CMD_PROFILE_DATA = 0x83
CMD_ERROR = 0xE0

CONTAINER_MAGIC = b"ACS1"
MODE_RAW = 0
MODE_ARITH = 1

ERR_MAP = {
    0x01: "ERR_BAD_CHECKSUM",
    0x02: "ERR_BAD_STATE",
    0x03: "ERR_OVERSIZE",
    0x04: "ERR_TIMEOUT",
    0x05: "ERR_ENCODER",
}


def checksum(cmd: int, payload: bytes) -> int:
    length = len(payload)
    value = cmd ^ (length & 0xFF) ^ ((length >> 8) & 0xFF)
    for byte in payload:
        value ^= byte
    return value & 0xFF


def pack_frame(cmd: int, payload: bytes = b"") -> bytes:
    length = len(payload)
    return bytes([SOF, cmd, length & 0xFF, (length >> 8) & 0xFF]) + payload + bytes([checksum(cmd, payload)])


def read_exact(ser: serial.Serial, count: int) -> bytes:
    data = bytearray()
    while len(data) < count:
        chunk = ser.read(count - len(data))
        if not chunk:
            raise TimeoutError(f"Timeout lendo {count} bytes ({len(data)} recebidos)")
        data.extend(chunk)
    return bytes(data)


def read_frame(ser: serial.Serial) -> tuple[int, bytes]:
    while True:
        sof = ser.read(1)
        if not sof:
            raise TimeoutError("Timeout aguardando SOF")
        if sof[0] == SOF:
            break

    header = read_exact(ser, 3)
    cmd = header[0]
    length = header[1] | (header[2] << 8)
    payload = read_exact(ser, length)
    rx_checksum = read_exact(ser, 1)[0]
    expected = checksum(cmd, payload)
    if rx_checksum != expected:
        raise ValueError(f"Checksum invalido: rx=0x{rx_checksum:02X} expected=0x{expected:02X}")
    return cmd, payload


def wait_ack(ser: serial.Serial, expected_cmd: int, verbose: bool, early_compressed: bytearray) -> None:
    while True:
        cmd, payload = read_frame(ser)

        if cmd == CMD_ACK:
            echoed = payload[0] if payload else None
            if echoed != expected_cmd:
                raise RuntimeError(f"ACK inesperado: 0x{echoed:02X} (esperado 0x{expected_cmd:02X})")
            if verbose:
                print(f"[ACK] comando=0x{echoed:02X}")
            return

        if cmd == CMD_COMPRESSED_DATA:
            early_compressed.extend(payload)
            if verbose:
                print(f"[RX] COMPRESSED_DATA precoce {len(payload)} bytes (acumulado={len(early_compressed)})")
            continue

        if cmd == CMD_PROFILE_DATA:
            # Telemetria pode chegar antes do ACK em cenarios com buffers seriais.
            continue

        if cmd == CMD_NACK:
            code = payload[0] if payload else 0xFF
            raise RuntimeError(f"NACK: {ERR_MAP.get(code, f'0x{code:02X}')}")

        if cmd == CMD_ERROR:
            code = payload[0] if payload else 0xFF
            raise RuntimeError(f"ERROR: {ERR_MAP.get(code, f'0x{code:02X}')}")

        if cmd == CMD_END_OUTPUT:
            raise RuntimeError("END_OUTPUT recebido antes do ACK esperado")

        raise RuntimeError(f"Resposta inesperada: cmd=0x{cmd:02X}")


def parse_profile_payload(payload: bytes) -> Dict[str, int]:
    if len(payload) != 20:
        raise RuntimeError(f"PROFILE payload invalido: {len(payload)} bytes")

    return {
        "total_algo_us": struct.unpack_from("<I", payload, 0)[0],
        "start_us": struct.unpack_from("<I", payload, 4)[0],
        "process_us": struct.unpack_from("<I", payload, 8)[0],
        "finish_us": struct.unpack_from("<I", payload, 12)[0],
        "process_calls": struct.unpack_from("<I", payload, 16)[0],
    }


def receive_compressed(ser: serial.Serial, verbose: bool, initial_data: bytes = b"") -> Tuple[bytes, Optional[Dict[str, int]]]:
    compressed = bytearray(initial_data)
    reported_total = None
    profile_data = None
    if verbose and compressed:
        print(f"[INFO] Ja existem {len(compressed)} bytes comprimidos recebidos durante DATA")
    while True:
        cmd, payload = read_frame(ser)
        if cmd == CMD_COMPRESSED_DATA:
            compressed.extend(payload)
            if verbose:
                print(f"[RX] COMPRESSED_DATA {len(payload)} bytes (acumulado={len(compressed)})")
        elif cmd == CMD_PROFILE_DATA:
            profile_data = parse_profile_payload(payload)
            if verbose:
                print(
                    "[RX] PROFILE total_us={} start_us={} process_us={} finish_us={} process_calls={}".format(
                        profile_data["total_algo_us"],
                        profile_data["start_us"],
                        profile_data["process_us"],
                        profile_data["finish_us"],
                        profile_data["process_calls"],
                    )
                )
        elif cmd == CMD_END_OUTPUT:
            if len(payload) != 4:
                raise RuntimeError("END_OUTPUT com payload invalido")
            reported_total = struct.unpack("<I", payload)[0]
            break
        elif cmd == CMD_NACK:
            code = payload[0] if payload else 0xFF
            raise RuntimeError(f"NACK durante recebimento: {ERR_MAP.get(code, f'0x{code:02X}')}")
        elif cmd == CMD_ERROR:
            code = payload[0] if payload else 0xFF
            raise RuntimeError(f"ERROR da placa: {ERR_MAP.get(code, f'0x{code:02X}')}")
        else:
            raise RuntimeError(f"Comando inesperado durante output: 0x{cmd:02X}")

    if reported_total is not None and reported_total != len(compressed):
        raise RuntimeError(f"Tamanho final divergente: placa={reported_total}, host={len(compressed)}")

    return bytes(compressed), profile_data


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Envia arquivo para STM32 via UART e recebe comprimido.")
    parser.add_argument("--port", required=True, help="Porta serial (ex: /dev/tty.usbserial-0001)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate")
    parser.add_argument("--in", dest="input_path", required=True, help="Arquivo de entrada")
    parser.add_argument("--out", dest="output_path", required=True, help="Arquivo binario de saida")
    parser.add_argument("--max-bytes", type=int, default=4096, help="Limite maximo de entrada")
    parser.add_argument("--chunk", type=int, default=32, help="Payload por pacote DATA (<=2048)")
    parser.add_argument("--timeout", type=float, default=1.0, help="Timeout serial em segundos")
    parser.add_argument("--verbose", action="store_true", help="Mostra logs detalhados")
    parser.add_argument(
        "--force-compressed",
        action="store_true",
        help="Salva sempre payload comprimido, mesmo que fique maior que o original",
    )
    parser.add_argument("--repeat", type=int, default=1, help="Quantidade de repeticoes para benchmark")
    parser.add_argument(
        "--runs-json-dir",
        dest="runs_json_dir",
        help="Diretorio para salvar runs.json com vetor de todas as repeticoes (default: <out_stem>_runs_json)",
    )
    return parser.parse_args()


def compute_stddev(values) -> float:
    if len(values) <= 1:
        return 0.0
    mean = sum(values) / len(values)
    variance = sum((value - mean) * (value - mean) for value in values) / (len(values) - 1)
    return math.sqrt(variance)


def build_metric_summary_us(values: list[float]) -> Dict[str, Optional[int]]:
    if not values:
        return {"mean": None, "min": None, "max": None, "stddev": None}
    mean = sum(values) / len(values)
    return {
        "mean": round(mean),
        "min": round(min(values)),
        "max": round(max(values)),
        "stddev": round(compute_stddev(values)),
    }


def build_runs_summary(
    runs_data: list[Dict[str, object]],
    transaction_times_us: list[int],
    algorithm_times: list[int],
) -> Dict[str, object]:
    summary: Dict[str, object] = {
        "repeat_count": len(runs_data),
        "transaction_time_us": build_metric_summary_us([float(value) for value in transaction_times_us]),
    }

    if algorithm_times:
        summary["algorithm_time_us"] = build_metric_summary_us([float(value) for value in algorithm_times])

        start_values = [
            float(run["algorithm_breakdown_us"]["start_us"])
            for run in runs_data
            if isinstance(run.get("algorithm_breakdown_us"), dict)
            and run["algorithm_breakdown_us"].get("start_us") is not None
        ]
        process_values = [
            float(run["algorithm_breakdown_us"]["process_us"])
            for run in runs_data
            if isinstance(run.get("algorithm_breakdown_us"), dict)
            and run["algorithm_breakdown_us"].get("process_us") is not None
        ]
        finish_values = [
            float(run["algorithm_breakdown_us"]["finish_us"])
            for run in runs_data
            if isinstance(run.get("algorithm_breakdown_us"), dict)
            and run["algorithm_breakdown_us"].get("finish_us") is not None
        ]

        summary["algorithm_breakdown_us"] = {
            "start_us": build_metric_summary_us(start_values),
            "process_us": build_metric_summary_us(process_values),
            "finish_us": build_metric_summary_us(finish_values),
        }

    return summary


def build_run_data(
    run_idx: int,
    args: argparse.Namespace,
    input_path: Path,
    output_path: Path,
    input_size: int,
    transaction_time_us: int,
    profile_data: Optional[Dict[str, int]],
) -> Dict[str, object]:
    return {
        "run_index": run_idx,
        "port": args.port,
        "baud": args.baud,
        "chunk": args.chunk,
        "timeout_s": args.timeout,
        "input_path": str(input_path),
        "output_path": str(output_path),
        "input_size_bytes": input_size,
        "transaction_time_us": transaction_time_us,
        "algorithm_time_us": profile_data["total_algo_us"] if profile_data else None,
        "algorithm_breakdown_us": {
            "start_us": profile_data["start_us"] if profile_data else None,
            "process_us": profile_data["process_us"] if profile_data else None,
            "finish_us": profile_data["finish_us"] if profile_data else None,
        },
        "process_calls": profile_data["process_calls"] if profile_data else None,
    }


def resolve_runs_json_dir(args: argparse.Namespace, output_path: Path) -> Path:
    if args.runs_json_dir:
        return Path(args.runs_json_dir)
    return output_path.parent / f"{output_path.stem}_runs_json"


def write_runs_json(
    runs_data: list[Dict[str, object]],
    transaction_times_us: list[int],
    algorithm_times: list[int],
    args: argparse.Namespace,
    output_path: Path,
) -> Path:
    runs_dir = resolve_runs_json_dir(args, output_path)
    runs_dir.mkdir(parents=True, exist_ok=True)
    runs_file = runs_dir / "runs.json"
    payload = {
        "runs": runs_data,
        "summary": build_runs_summary(runs_data, transaction_times_us, algorithm_times),
    }
    runs_file.write_text(json.dumps(payload, indent=2, ensure_ascii=True), encoding="utf-8")
    return runs_file


def main() -> int:
    args = parse_args()
    input_path = Path(args.input_path)
    output_path = Path(args.output_path)

    if args.chunk <= 0 or args.chunk > 2048:
        print("Erro: --chunk deve estar entre 1 e 2048", file=sys.stderr)
        return 2

    if args.repeat <= 0:
        print("Erro: --repeat deve ser >= 1", file=sys.stderr)
        return 2

    data = input_path.read_bytes()
    if len(data) > args.max_bytes:
        print(
            f"Erro: arquivo possui {len(data)} bytes e excede limite {args.max_bytes}",
            file=sys.stderr,
        )
        return 2

    print(f"[INFO] Entrada: {input_path} ({len(data)} bytes)")
    print(f"[INFO] Saida: {output_path}")
    print(f"[INFO] Porta: {args.port} @ {args.baud}")

    transaction_times_us: list[int] = []
    algorithm_times = []
    runs_data: list[Dict[str, object]] = []
    compressed = b""

    for run_idx in range(args.repeat):
        start_time = time.time()
        with serial.Serial(args.port, args.baud, timeout=args.timeout) as ser:
            ser.reset_input_buffer()
            ser.reset_output_buffer()

            ser.write(pack_frame(CMD_START, struct.pack("<I", len(data))))
            early_compressed = bytearray()

            wait_ack(ser, CMD_START, args.verbose, early_compressed)

            offset = 0
            packet_count = 0
            while offset < len(data):
                chunk = data[offset : offset + args.chunk]
                ser.write(pack_frame(CMD_DATA, chunk))
                wait_ack(ser, CMD_DATA, args.verbose, early_compressed)
                offset += len(chunk)
                packet_count += 1

            if args.verbose:
                print(f"[INFO] Pacotes DATA enviados: {packet_count}")

            ser.write(pack_frame(CMD_END_INPUT))
            compressed, profile_data = receive_compressed(ser, args.verbose, bytes(early_compressed))

        elapsed = time.time() - start_time
        elapsed_us = round(elapsed * 1_000_000)
        transaction_times_us.append(elapsed_us)
        if profile_data is not None:
            algorithm_times.append(profile_data["total_algo_us"])
        print(f"[RUN {run_idx + 1}] tempo_total_transacao_us={elapsed_us}")
        if profile_data is not None:
            print(
                f"[RUN {run_idx + 1}] tempo_algoritmo_stm32_us={profile_data['total_algo_us']} "
                f"(start={profile_data['start_us']} process={profile_data['process_us']} finish={profile_data['finish_us']} calls={profile_data['process_calls']})"
            )
        else:
            print(f"[RUN {run_idx + 1}] tempo_algoritmo_stm32_us=NA (telemetria nao recebida)")

        runs_data.append(
            build_run_data(
                run_idx=run_idx + 1,
                args=args,
                input_path=input_path,
                output_path=output_path,
                input_size=len(data),
                transaction_time_us=elapsed_us,
                profile_data=profile_data,
            )
        )

    runs_json_file = write_runs_json(runs_data, transaction_times_us, algorithm_times, args, output_path)

    elapsed_us = transaction_times_us[-1]
    if (not args.force_compressed) and (len(compressed) >= len(data)):
        mode = MODE_RAW
        payload = data
        if args.verbose:
            print("[INFO] Sem ganho de compressao: salvando em modo RAW.")
    else:
        mode = MODE_ARITH
        payload = compressed
        if args.verbose:
            print("[INFO] Salvando em modo ARITH.")

    container = bytearray()
    container.extend(CONTAINER_MAGIC)
    container.append(mode)
    container.extend(struct.pack("<I", len(data)))
    container.extend(struct.pack("<I", len(payload)))
    container.extend(payload)
    output_path.write_bytes(container)

    ratio = (len(payload) / len(data)) if data else 0.0
    print(f"[OK] Payload recebido da placa: {len(compressed)} bytes")
    print(f"[OK] Modo salvo no arquivo: {'ARITH' if mode == MODE_ARITH else 'RAW'}")
    print(f"[OK] Tamanho final payload/original: {ratio:.4f}")
    print(f"[OK] Tempo total: {elapsed_us} us")
    if algorithm_times:
        algo_min = min(algorithm_times)
        algo_max = max(algorithm_times)
        algo_avg = round(sum(algorithm_times) / len(algorithm_times))
        algo_std = round(compute_stddev(algorithm_times))
        print(
            f"[OK] Tempo algoritmo STM32 (us): media={algo_avg} min={algo_min} max={algo_max} "
            f"desvio_padrao={algo_std} n={len(algorithm_times)}"
        )
    if transaction_times_us:
        tx_min = min(transaction_times_us)
        tx_max = max(transaction_times_us)
        tx_avg = round(sum(transaction_times_us) / len(transaction_times_us))
        tx_std = round(compute_stddev([float(value) for value in transaction_times_us]))
        print(
            f"[OK] Tempo transacao host (us): media={tx_avg} min={tx_min} max={tx_max} "
            f"desvio_padrao={tx_std} n={len(transaction_times_us)}"
        )
    print(f"[OK] JSON consolidado (vetor de execucoes): {runs_json_file}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
