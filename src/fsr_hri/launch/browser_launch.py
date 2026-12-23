import webbrowser
import time
import pyautogui

# Open the URL in the default browser
webbrowser.open("http://localhost:8080")

# Wait a moment for the browser window to open and gain focus
time.sleep(2)

# Simulate pressing F11 (Use 'command', 'ctrl', 'f' for macOS)
pyautogui.press("f11")