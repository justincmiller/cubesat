"""Compile and run host tests with GCC; no board or firmware toolchain required."""
import argparse
from pathlib import Path
import subprocess
import sys


cases = {
    "controller_modes": "-IController/Inc -Icommunications/Inc tests/controller_modes.cpp Controller/Src/Controller.cpp",
    "manual_yaw": "-IController/Inc -Icommunications/Inc tests/manual_yaw.cpp Controller/Src/Controller.cpp communications/Src/CubeSatLink.cpp",
    "power_budget": "-IController/Inc -Icommunications/Inc tests/power_budget.cpp Controller/Src/PowerBudget.cpp Controller/Src/Controller.cpp",
    "light_processor": "-IController/Inc tests/light_processor.cpp Controller/Src/LightProcessor.cpp",
    "auto_yaw": "-IController/Inc tests/auto_yaw.cpp Controller/Src/AutoControl.cpp",
    "imu_math": "-IController/Inc tests/imu_math.cpp Controller/Src/imu.cpp",
    "wheel_control": "-IController/Inc tests/wheel_control.cpp Controller/Src/WheelControl.cpp",
    "wheel_task": "-Itests/wheel_stubs -Itests/actuator_stubs -IController/Inc -Icommunications/Inc tests/wheel_task.cpp Controller/Src/WheelControl.cpp Controller/Src/PowerBudget.cpp Controller/Src/power_guard.cpp Controller/Src/Controller.cpp",
    "wheel_driver": "-Itests/wheel_driver_stubs -IController/Inc -ICore/Inc tests/wheel_driver.cpp Controller/Src/WheelDriver.cpp",
    "panel_control": "-IController/Inc -Icommunications/Inc tests/panel_control.cpp Controller/Src/PanelControl.cpp Controller/Src/Controller.cpp communications/Src/CubeSatLink.cpp",
    "panel_task": "-Itests/wheel_stubs -Itests/actuator_stubs -IController/Inc -Icommunications/Inc tests/panel_task.cpp Controller/Src/PanelControl.cpp Controller/Src/PowerBudget.cpp Controller/Src/power_guard.cpp Controller/Src/Controller.cpp",
    "panel_driver": "-Itests/panel_driver_stubs -IController/Inc -ICore/Inc tests/panel_driver.cpp Controller/Src/PanelDriver.cpp Controller/Src/PanelControl.cpp",
    "actuator_supervisor": "-Itests/actuator_stubs -IController/Inc -Icommunications/Inc tests/actuator_supervisor.cpp Controller/Src/Actuators.cpp Controller/Src/AutoControl.cpp Controller/Src/ActuatorConfig.cpp Controller/Src/Controller.cpp Controller/Src/wheel_task.cpp Controller/Src/WheelControl.cpp Controller/Src/panel_task.cpp Controller/Src/PanelControl.cpp Controller/Src/power_guard.cpp Controller/Src/PowerBudget.cpp communications/Src/ActuatorDiagnostics.cpp",
    "controller_replies": "-Itests/actuator_stubs -IController/Inc -Icommunications/Inc tests/controller_replies.cpp communications/Src/ActuatorDiagnostics.cpp communications/Src/Telemetry.cpp",
    "uart_arrival": "-Itests/uart_stubs -Icommunications/Inc -Itests/actuator_stubs tests/uart_arrival.cpp communications/Src/CubeSatLink_uart.cpp communications/Src/CubeSatLink.cpp",
    "ground_station_replies": "-Itests/actuator_stubs -IGroundStation/Inc -Icommunications/Inc tests/ground_station_replies.cpp communications/Src/ActuatorDiagnostics.cpp communications/Src/Telemetry.cpp communications/Src/CubeSatLink.cpp",
    "ground_station_console": "-Itests/console_stubs -Itests/actuator_stubs -IGroundStation/Inc -Icommunications/Inc tests/ground_station_console.cpp",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="g++")
    args = parser.parse_args()
    projectRoot = Path(__file__).resolve().parent.parent
    buildDirectory = projectRoot / "build"
    buildDirectory.mkdir(exist_ok=True)
    commonArgs = ["-std=c++23", "-Wall", "-Wextra", "-Werror", "-static-libstdc++", "-static-libgcc"]
    for name, sourceArgs in cases.items():
        executable = buildDirectory / f"{name}_tests.exe"
        subprocess.run([args.compiler, *commonArgs, *sourceArgs.split(), "-o", str(executable)], cwd=projectRoot, check=True)
        subprocess.run([str(executable)], cwd=projectRoot, check=True)
        print(f"PASS {name}", flush=True)
    print(f"All {len(cases)} host executables passed.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (OSError, subprocess.CalledProcessError) as error:
        print(error, file=sys.stderr)
        sys.exit(1)
