## MiniArm LLM Agent (Serial Gestures)

This agent lets a model trigger Arduino gestures over USB serial.

### 1) Flash the Arduino

Upload `Gestures/Gestures.ino` to your board.

Serial commands supported by the sketch:
- `N` = nod_yes
- `S` = shake_no
- `W` = wave
- `P` = return to snake pose

### 2) Install Python deps

```bash
python -m pip install -r requirements.txt
```

### 3) Run

Set your OpenAI API key in your environment (recommended):

PowerShell:
```powershell
$env:OPENAI_API_KEY="YOUR_KEY"
```

Then run:

```bash
python agent.py --port COM3
```

### Voice mode (push-to-talk)

Install dependencies (already in `requirements.txt`), then run:

```bash
python agent.py --port COM3 --voice
```

Usage:
- Press **Enter** at the prompt to record ~4 seconds, then it will transcribe and run the command.
- Or type text commands normally.

Optional flags:
- `--voice-seconds 6` (record longer)
- `--voice-device <index>` (pick a specific microphone device)

### Notes

- Find the correct port in Arduino IDE: Tools -> Port.
- If you want to bypass the model, you can send commands directly:
  - type `N`, `S`, `W`, or `P` into the agent prompt.
