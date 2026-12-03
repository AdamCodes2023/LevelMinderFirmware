import os
import esptool
import serial.tools.list_ports
import tkinter as tk
from tkinter import filedialog, messagebox


# Standard PlatformIO ESP32-S3 flash offsets
FLASH_OFFSETS = {
    "bootloader": "0x0",
    "partitions": "0x8000",
    "boot_app0": "0xe000",   # Optional (used by Arduino framework OTA)
    "firmware": "0x10000",
}

STANDARD_BIN_NAMES = {"bootloader.bin", "partitions.bin", "boot_app0.bin"}


def list_serial_ports():
    """List available COM ports with descriptions."""
    return [(port.device, port.description) for port in serial.tools.list_ports.comports()]


def select_com_port(root):
    """Popup to select COM port."""
    ports = list_serial_ports()
    if not ports:
        messagebox.showerror("Error", "No COM ports found. Connect your LevelMinder and try again.")
        return None

    port_window = tk.Toplevel(root)
    port_window.title("Select COM Port")

    port_options = [f"{dev} ({desc})" for dev, desc in ports]
    selected_port = tk.StringVar(port_window)
    selected_port.set(port_options[0])

    confirmed = False

    tk.Label(port_window, text="Choose COM Port:").pack(pady=5, padx=15)
    tk.OptionMenu(port_window, selected_port, *port_options).pack(pady=5, padx=15)

    def confirm():
        nonlocal confirmed
        confirmed = True
        port_window.destroy()

    tk.Button(port_window, text="OK", command=confirm).pack(pady=10)
    port_window.protocol("WM_DELETE_WINDOW", port_window.destroy)
    port_window.wait_window()

    if not confirmed:
        return None

    # Extract just the device port (e.g., COM3)
    return selected_port.get().split(" ")[0]


def select_firmware_folder():
    """Popup to select the folder containing PlatformIO firmware files."""
    return filedialog.askdirectory(title="Select Firmware Update Folder")


def collect_firmware_files(folder_path):
    """
    Locate ESP32-S3 PlatformIO build binaries in folder_path and map them to
    their flash offsets. Non-flashable files (such as .elf) are ignored.
    """
    files_in_dir = [
        f for f in os.listdir(folder_path)
        if os.path.isfile(os.path.join(folder_path, f))
    ]
    lower_map = {f.lower(): os.path.join(folder_path, f) for f in files_in_dir}

    bootloader_path = lower_map.get("bootloader.bin")
    partitions_path = lower_map.get("partitions.bin")
    boot_app0_path = lower_map.get("boot_app0.bin")

    # Find the custom-named firmware binary containing "update"
    update_matches = [
        os.path.join(folder_path, f)
        for f in files_in_dir
        if f.lower().endswith(".bin")
        and "update" in f.lower()
        and f.lower() not in STANDARD_BIN_NAMES
    ]

    missing = []
    if not bootloader_path:
        missing.append("bootloader.bin")
    if not partitions_path:
        missing.append("partitions.bin")
    if not update_matches:
        missing.append("*update*.bin (main firmware binary)")

    if missing:
        raise FileNotFoundError(
            "Missing required firmware file(s) in the selected folder:\n\n- "
            + "\n- ".join(missing)
        )

    if len(update_matches) > 1:
        names = [os.path.basename(p) for p in update_matches]
        raise ValueError(
            "Multiple firmware binaries containing 'update' were found. "
            "Keep only one in the folder:\n\n- " + "\n- ".join(names)
        )

    flash_plan = [
        (FLASH_OFFSETS["bootloader"], bootloader_path),
        (FLASH_OFFSETS["partitions"], partitions_path),
    ]
    if boot_app0_path:
        flash_plan.append((FLASH_OFFSETS["boot_app0"], boot_app0_path))

    flash_plan.append((FLASH_OFFSETS["firmware"], update_matches[0]))
    return flash_plan


def flash_firmware(port, flash_plan, erase_all=True):
    """Flash combined firmware images to LevelMinder (ESP32-S3)."""
    try:
        esptool_args = [
            "--chip", "esp32s3",
            "--port", port,
            "--baud", "921600",
            "write_flash", "-z",
            "--flash_mode", "dio",
            "--flash_freq", "80m",
            "--flash_size", "detect",
        ]
        if erase_all:
            esptool_args.append("--erase-all")

        for offset, path in flash_plan:
            esptool_args.extend([offset, path])

        print(f"Running esptool with args: {esptool_args}")
        esptool.main(esptool_args)

        summary = "\n".join(
            f"  {offset}  <-  {os.path.basename(path)}"
            for offset, path in flash_plan
        )
        messagebox.showinfo(
            "Success",
            f"Flashed firmware to {port} successfully:\n\n{summary}"
        )
    except SystemExit as e:
        if e.code not in (0, None):
            messagebox.showerror("Flashing Error", f"esptool exited with code {e.code}.")
    except Exception as e:
        messagebox.showerror("Flashing Error", str(e))


def main():
    root = tk.Tk()
    root.withdraw()
    try:
        port = select_com_port(root)
        if not port:
            return

        folder = select_firmware_folder()
        if not folder:
            messagebox.showwarning("Canceled", "No firmware folder selected.")
            return

        try:
            flash_plan = collect_firmware_files(folder)
        except (FileNotFoundError, ValueError) as e:
            messagebox.showerror("Invalid Firmware Folder", str(e))
            return

        flash_firmware(port, flash_plan)
    finally:
        root.destroy()


if __name__ == "__main__":
    main()