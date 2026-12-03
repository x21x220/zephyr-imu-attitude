"""Open the project's recorded hardware demonstration on Windows."""

from pathlib import Path

from tools.plot_serial import main


if __name__ == "__main__":
    main(["--replay", str(Path(__file__).with_name("nucleo-imu-demo.csv"))])
