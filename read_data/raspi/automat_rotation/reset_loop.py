#!/usr/bin/env python3
import subprocess
import time

CMD = ["sudo", "st-flash", "--serial", "52FF6C066677525356330887", "reset"]
RUNS = 10
INTERVAL_SEC = 44

def main():
    for i in range(1, RUNS + 1):
        print(f"[{i}/{RUNS}] Running: {' '.join(CMD)}")
        try:
            subprocess.run(CMD, check=True)
            print(f"[{i}/{RUNS}] OK")
        except subprocess.CalledProcessError as e:
            print(f"[{i}/{RUNS}] FAILED (exit code {e.returncode})")
        except KeyboardInterrupt:
            print("\nInterrupted by user.")
            return

        if i < RUNS:
            print(f"Sleeping {INTERVAL_SEC}s...\n")
            time.sleep(INTERVAL_SEC)

    print("Done.")

if __name__ == "__main__":
    main()
