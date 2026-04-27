import argparse
import json
import os
import select
import sys
import tempfile
import time
from typing import Any, Dict, Optional

import numpy as np  # type: ignore
import serial  # type: ignore
import sounddevice as sd  # type: ignore
import soundfile as sf  # type: ignore
from openai import OpenAI


TOOLS = [
    {
        "type": "function",
        "name": "nod_yes",
        "description": "Trigger the robot's nod-yes gesture.",
        "parameters": {"type": "object", "properties": {}, "required": []},
    },
    {
        "type": "function",
        "name": "shake_no",
        "description": "Trigger the robot's shake-no gesture.",
        "parameters": {"type": "object", "properties": {}, "required": []},
    },
    {
        "type": "function",
        "name": "wave",
        "description": "Trigger the robot's wave gesture.",
        "parameters": {"type": "object", "properties": {}, "required": []},
    },
    {
        "type": "function",
        "name": "pose_snake",
        "description": "Return the robot to its snake idle pose.",
        "parameters": {"type": "object", "properties": {}, "required": []},
    },
]

SYSTEM_TOOL_PROMPT = (
    "You are controlling a MiniArm robot over USB serial. "
    "You must choose exactly ONE action tool when the user asks to the arm to do something. "
    "Available tools: nod_yes, shake_no, wave, pose_snake. "
    "If the user intent is unclear, call pose_snake. "
    "Do not call more than one tool."
)

SYSTEM_CHAT_PROMPT = (
    "You are chatting with a user about the MiniArm. "
    "Be friendly and concise. Mention what action you triggered on the robot."
)


def send_serial(ser: serial.Serial, cmd: str) -> None:
    # Newline helps if other monitors/tools are involved; Arduino drains buffer anyway.
    ser.write((cmd + "\n").encode("ascii"))
    ser.flush()


def read_available_lines(ser: serial.Serial, max_seconds: float = 0.5) -> list[str]:
    lines: list[str] = []
    deadline = time.time() + max_seconds
    while time.time() < deadline:
        try:
            b = ser.readline()
        except Exception:
            break
        if not b:
            break
        try:
            lines.append(b.decode("utf-8", errors="replace").rstrip())
        except Exception:
            lines.append(repr(b))
    return lines


def handle_tool_call(ser: serial.Serial, name: str, args: Dict[str, Any]) -> str:
    if name == "nod_yes":
        send_serial(ser, "N")
        return "Sent N"
    if name == "shake_no":
        send_serial(ser, "S")
        return "Sent S"
    if name == "wave":
        send_serial(ser, "W")
        return "Sent W"
    if name == "pose_snake":
        send_serial(ser, "P")
        return "Sent P"
    return f"Unknown tool: {name}"

def _get(obj: Any, key: str, default: Any = None) -> Any:
    if isinstance(obj, dict):
        return obj.get(key, default)
    return getattr(obj, key, default)


def _iter_function_calls(resp: Any):
    """
    Yields tuples (name, arguments_json_str) for function tool calls.
    Supports both dict-like and attribute-like SDK response objects.
    """
    for item in _get(resp, "output", []) or []:
        item_type = _get(item, "type")
        if item_type == "function_call":
            yield _get(item, "name"), _get(item, "arguments")
        # Some SDK variants may label tool calls differently; try best-effort.
        elif item_type == "tool_call":
            if _get(item, "tool_type") == "function":
                yield _get(item, "name"), _get(item, "arguments")


def maybe_direct_command(user_text: str) -> Optional[str]:
    t = user_text.strip().upper()
    if t in {"N", "S", "W", "P"}:
        return t
    return None


def extract_response_text(resp: Any) -> str:
    """
    Best-effort extraction for various SDK shapes.
    """
    if hasattr(resp, "output_text") and getattr(resp, "output_text"):
        return str(getattr(resp, "output_text"))

    out = _get(resp, "output", [])
    if not out:
        return ""

    # Try to find the first textual-ish content.
    for item in out:
        item_type = _get(item, "type")
        if item_type in {"message", "output_text"}:
            content = _get(item, "content", None)
            if isinstance(content, list) and content:
                first = content[0]
                text = _get(first, "text")
                if text:
                    return str(text)
        if item_type == "text":
            text = _get(item, "text")
            if text:
                return str(text)

    return ""

def record_wav_until_stop(
    *,
    max_seconds: float,
    samplerate: int = 16000,
    channels: int = 1,
    device: Optional[int] = None,
) -> str:
    """
    Records from the microphone until either:
    - the user presses Enter again (stop early), or
    - max_seconds elapses

    Note: On Windows terminals, holding Enter does NOT repeatedly signal stop;
    press Enter once to start, then press Enter again to stop.
    """
    chunks: list[np.ndarray] = []
    stop = False

    def callback(indata, frames, t, status):  # noqa: ANN001
        if stop:
            raise sd.CallbackStop()
        chunks.append(indata.copy())

    print("[voice] Recording... press Enter again to STOP (or wait for max time).")

    def stdin_enter_pressed() -> bool:
        # Windows: non-blocking console key read.
        if os.name == "nt":
            try:
                import msvcrt  # type: ignore
            except Exception:
                return False
            pressed = False
            while msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("\r", "\n"):
                    pressed = True
            return pressed

        # POSIX: non-blocking stdin read.
        r, _, _ = select.select([sys.stdin], [], [], 0)
        if not r:
            return False
        try:
            line = sys.stdin.readline()
        except Exception:
            return False
        return True if line else False

    with sd.InputStream(
        samplerate=samplerate,
        channels=channels,
        dtype="int16",
        device=device,
        callback=callback,
    ):
        deadline = time.time() + max_seconds
        while time.time() < deadline:
            if stdin_enter_pressed():
                stop = True
                break
            time.sleep(0.02)

    if not chunks:
        tmp = tempfile.NamedTemporaryFile(delete=False, suffix=".wav")
        tmp.close()
        sf.write(tmp.name, np.zeros((1, channels), dtype="int16"), samplerate, subtype="PCM_16")
        return tmp.name

    audio = np.concatenate(chunks, axis=0)
    tmp = tempfile.NamedTemporaryFile(delete=False, suffix=".wav")
    tmp.close()
    sf.write(tmp.name, audio, samplerate, subtype="PCM_16")
    return tmp.name


def transcribe_wav(client: OpenAI, wav_path: str, *, model: str = "gpt-4o-mini-transcribe") -> str:
    with open(wav_path, "rb") as f:
        t = client.audio.transcriptions.create(
            model=model,
            file=f,
        )
    # SDK returns a text field (string) for transcription output.
    text = getattr(t, "text", None)
    return (text or "").strip()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True, help="Serial port (e.g. COM3)")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument(
        "--model",
        default=os.environ.get("OPENAI_MODEL", "gpt-4.1-mini"),
        help="OpenAI model name (or set OPENAI_MODEL)",
    )
    parser.add_argument(
        "--voice",
        action="store_true",
        help="Enable voice input (press Enter to start recording; press Enter again to stop early).",
    )
    parser.add_argument(
        "--voice-seconds",
        type=float,
        default=12.0,
        help="Maximum recording duration for each voice command (seconds).",
    )
    parser.add_argument(
        "--voice-device",
        type=int,
        default=None,
        help="Optional sounddevice input device index.",
    )
    parser.add_argument(
        "--transcribe-model",
        default=os.environ.get("OPENAI_TRANSCRIBE_MODEL", "gpt-4o-mini-transcribe"),
        help="Transcription model (or set OPENAI_TRANSCRIBE_MODEL).",
    )
    args = parser.parse_args()

    client = OpenAI()

    print(f"Opening serial {args.port} @ {args.baud} ...")
    with serial.Serial(args.port, args.baud, timeout=0.2) as ser:
        # Give Arduino time to reset after opening the port.
        time.sleep(2.0)
        for line in read_available_lines(ser, max_seconds=0.8):
            if line:
                print(f"[arduino] {line}")
        if args.voice:
            print(
                "Ready (voice mode). Press Enter to START recording, then Enter again to STOP early, "
                "or type text commands. Ctrl+C to exit."
            )
        else:
            print("Ready. Type a request (e.g. 'wave') or N/S/W/P. Ctrl+C to exit.")

        # Keep a short rolling chat history for conversational responses.
        chat_history: list[Dict[str, str]] = []

        while True:
            try:
                if args.voice:
                    prompt = "> (Enter=start voice) "
                else:
                    prompt = "> "
                user_text = input(prompt).strip()
            except (EOFError, KeyboardInterrupt):
                print()
                return 0

            if args.voice and not user_text:
                wav_path = record_wav_until_stop(
                    max_seconds=args.voice_seconds,
                    device=args.voice_device,
                )
                try:
                    spoken = transcribe_wav(client, wav_path, model=args.transcribe_model)
                finally:
                    try:
                        os.unlink(wav_path)
                    except OSError:
                        pass

                if not spoken:
                    print("[voice] (no speech detected)")
                    continue
                user_text = spoken
                print(f"[voice] {user_text}")

            if not user_text:
                continue

            direct = maybe_direct_command(user_text)
            if direct is not None:
                send_serial(ser, direct)
                print(f"[direct] sent {direct}")
                for line in read_available_lines(ser, max_seconds=1.0):
                    if line:
                        print(f"[arduino] {line}")
                # Add a friendly response without calling the model.
                friendly = {
                    "N": "Nod triggered.",
                    "S": "Shake triggered.",
                    "W": "Wave triggered.",
                    "P": "Back to snake pose.",
                }.get(direct, f"Sent {direct}.")
                print(friendly)
                chat_history.append({"role": "user", "content": user_text})
                chat_history.append({"role": "assistant", "content": friendly})
                continue

            # 1) Ask the model which tool to call (tool calling step).
            resp = client.responses.create(
                model=args.model,
                input=[
                    {
                        "role": "system",
                        "content": SYSTEM_TOOL_PROMPT,
                    },
                    *chat_history[-12:],
                    {"role": "user", "content": user_text},
                ],
                tools=TOOLS,
            )

            # 2) Execute any tool calls
            did_any = False
            tool_results: list[str] = []
            for fn, arguments in _iter_function_calls(resp):
                if not fn:
                    continue
                did_any = True
                fn_args = json.loads(arguments or "{}")
                result = handle_tool_call(ser, fn, fn_args)
                print(f"[tool] {fn} -> {result}")
                tool_results.append(f"{fn}: {result}")
                for line in read_available_lines(ser, max_seconds=1.2):
                    if line:
                        print(f"[arduino] {line}")

            if not did_any:
                # Fall back: if model didn't call a tool, park the arm.
                send_serial(ser, "P")
                print("[fallback] no tool call; sent P (snake pose)")
                tool_results.append("pose_snake: fallback sent P")
                for line in read_available_lines(ser, max_seconds=1.0):
                    if line:
                        print(f"[arduino] {line}")

            # 3) Ask the model to respond naturally to the user (no tools).
            tool_summary = "\n".join(tool_results) if tool_results else "(no tool results)"
            resp2 = client.responses.create(
                model=args.model,
                input=[
                    {"role": "system", "content": SYSTEM_CHAT_PROMPT},
                    *chat_history[-12:],
                    {"role": "user", "content": user_text},
                    {"role": "system", "content": f"Tool results:\n{tool_summary}"},
                ],
            )
            assistant_text = extract_response_text(resp2).strip()
            if not assistant_text:
                assistant_text = f"Done. Triggered: {tool_summary}"
            print(assistant_text)

            chat_history.append({"role": "user", "content": user_text})
            chat_history.append({"role": "assistant", "content": assistant_text})


if __name__ == "__main__":
    raise SystemExit(main())

