import sys
import os
if sys.platform == "win32":
    import ctypes
    try:
        user32 = ctypes.windll.user32
        hDefault = user32.OpenDesktopW("Default", 0, False, 0x01FF)
        if hDefault:
            user32.SetThreadDesktop(hDefault)
    except Exception:
        pass

import tkinter as tk
from tkinter import filedialog

def main():
    args = sys.argv[1:]
    try:
        root = tk.Tk()
        root.withdraw()
        root.wm_attributes('-topmost', 1)
        root.lift()
        root.focus_force()

        if args and args[0] == "--save":
            title = args[1] if len(args) > 1 else "Save Report"
            initial_dir = args[2] if len(args) > 2 else ""
            initial_file = args[3] if len(args) > 3 else "Flight_Report.pdf"
            ext = (args[4] if len(args) > 4 else "pdf").lower().lstrip(".")
            ext_map = {
                "tex": ([("LaTeX Document", "*.tex"), ("All Files", "*.*")], ".tex"),
                "param": ([("ArduPilot Parameter File", "*.param"), ("All Files", "*.*")], ".param"),
                "csv": ([("CSV Spreadsheet", "*.csv"), ("All Files", "*.*")], ".csv"),
                "pdf": ([("PDF Document", "*.pdf"), ("All Files", "*.*")], ".pdf"),
            }
            filetypes, defext = ext_map.get(ext, ([("All Files", "*.*")], f".{ext}" if ext else ""))
            out_path = filedialog.asksaveasfilename(
                master=root,
                title=title,
                initialdir=initial_dir or os.path.join(os.path.expanduser("~"), "Downloads"),
                initialfile=initial_file,
                defaultextension=defext,
                filetypes=filetypes,
            )
            root.destroy()
            if out_path:
                sys.stdout.write(os.path.normpath(out_path))
        else:
            title = args[0] if args else "Select Folder"
            folder = filedialog.askdirectory(master=root, title=title)
            root.destroy()
            if folder and os.path.exists(folder):
                sys.stdout.write(os.path.normpath(folder))
    except Exception as e:
        sys.stderr.write(str(e))

if __name__ == '__main__':
    main()
