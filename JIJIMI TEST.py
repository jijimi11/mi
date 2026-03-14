import os
import sys
import time
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
import serial
from PySide2 import QtWidgets

# --- 配置區 ---
ARDUINO_PORT = 'COM4'
MODEL_PATH = r"D:\HHM\mmWave\radar-gesture-recognition-chore-update-20250815\src\3d_cnn_model.pth"
SETTING_FILE = r"D:\HHM\mmWave\radar-gesture-recognition-chore-update-20250815\TempParam\K60168-Test-00256-008-v0.0.8-20230717_60cm"

try:
    arduino = serial.Serial(ARDUINO_PORT, 9600, timeout=0.1)
    print(f"✅ Arduino 連線成功: {ARDUINO_PORT}")
except:
    arduino = None

from gesture_gui_pyside import GestureGUI
from KKT_Module import kgl
from KKT_Module.DataReceive.Core import Results
from KKT_Module.DataReceive.DataReceiver import MultiResult4168BReceiver
from KKT_Module.FiniteReceiverMachine import FRM
from KKT_Module.SettingProcess.SettingConfig import SettingConfigs
from KKT_Module.SettingProcess.SettingProccess import SettingProc
from KKT_Module.GuiUpdater.GuiUpdater import Updater


class Gesture3DCNN(nn.Module):
    def __init__(self, num_classes=4):
        super().__init__()
        self.features = nn.Sequential(
            nn.Conv3d(2, 32, 3), nn.ReLU(), nn.MaxPool3d(2), nn.BatchNorm3d(32),
            nn.Conv3d(32, 64, 3), nn.ReLU(), nn.MaxPool3d(2), nn.BatchNorm3d(64),
            nn.Conv3d(64, 128, 3), nn.ReLU(), nn.MaxPool3d(2), nn.BatchNorm3d(128),
        )
        self.pool = nn.AdaptiveAvgPool3d((1, 1, 1))
        self.classifier = nn.Sequential(
            nn.Linear(128, 128), nn.ReLU(), nn.Dropout(0.5),
            nn.Linear(128, num_classes),
        )

    def forward(self, x):
        x = self.features(x)
        x = self.pool(x)
        x = x.view(x.size(0), -1)
        return self.classifier(x)


class OnlineInferenceContext:
    def __init__(self, model, device, window_size):
        self.model = model
        self.device = device
        self.window = window_size
        self.buffer = np.zeros((2, 32, 32, window_size), dtype=np.float32)
        self.collected = 0
        self.last_pred = "Background"


class InferenceUpdater(Updater):
    def __init__(self, ctx, gui):
        super().__init__()
        self.ctx = ctx
        self.gui = gui

    def update(self, res: Results):
        try:
            raw = res['feature_map'].data
            frame = np.transpose(raw, (2, 0, 1)).astype(np.float32) if raw.shape == (32, 32, 2) else raw
            self.ctx.buffer = np.roll(self.ctx.buffer, -1, axis=-1)
            self.ctx.buffer[..., -1] = frame
            self.ctx.collected += 1
            if self.ctx.collected < self.ctx.window: return

            win = np.transpose(np.expand_dims(self.ctx.buffer, 0), (0, 1, 4, 2, 3))
            x = torch.from_numpy(win).float().to(self.ctx.device)
            with torch.no_grad():
                probs = F.softmax(self.ctx.model(x), dim=1).cpu().numpy()[0]

            # --- 重點：根據你的觀察重新映射標籤 ---
            # Index 0: Background
            # Index 1: 原本是 Pat -> 實際是 Come
            # Index 2: 原本是 Wave -> 實際是 PatPat
            # Index 3: 原本是 Come -> 實際是 Wave

            p_bg = probs[0]
            p_come = probs[1]
            p_pat = probs[2]
            p_wave = probs[3]

            # 找出最大值
            top_idx = np.argmax(probs)
            current = "Background"

            if top_idx == 1:
                current = "Come"
            elif top_idx == 2:
                current = "PatPat"
            elif top_idx == 3:
                current = "Wave"

            # 門檻判斷 (調整 PatPat 靈敏度)
            final_gesture = current if probs[top_idx] > 0.35 else "Background"

            if final_gesture != self.ctx.last_pred and final_gesture != "Background":
                # 指令對齊 Arduino
                cmd = '0'
                if final_gesture == "Wave":
                    cmd = '1'
                elif final_gesture == "Come":
                    cmd = '2'
                elif final_gesture == "PatPat":
                    cmd = '3'

                print(f"\n✨ 偵測成功: {final_gesture} | 發送指令: {cmd}")
                if arduino: arduino.write(cmd.encode())

            self.ctx.last_pred = final_gesture
            # 更新 GUI 面板 (顯示正確的對應名稱)
            self.gui.update_probabilities(float(p_bg), float(p_pat), float(p_wave), float(p_come), final_gesture)

        except Exception as e:
            pass


def main():
    app = QtWidgets.QApplication(sys.argv)
    gui = GestureGUI()
    gui.show()
    kgl.setLib()
    try:
        kgl.ksoclib.connectDevice()
        ksp = SettingProc()
        cfg = SettingConfigs()
        cfg.Chip_ID = kgl.ksoclib.getChipID().split(' ')[0]
        cfg.Processes = ['Reset Device', 'Gen Process Script', 'Gen Param Dict', 'Get Gesture Dict', 'Set Script',
                         'Run SIC', 'Phase Calibration', 'Modulation On']
        cfg.setScriptDir(SETTING_FILE)
        ksp.startUp(cfg)
        kgl.ksoclib.writeReg(1, 0x50000504, 5, 5, 0)

        device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        model = Gesture3DCNN().to(device)
        model.load_state_dict(torch.load(MODEL_PATH, map_location=device), strict=False)
        model.eval()

        ctx = OnlineInferenceContext(model, device, 30)
        updater = InferenceUpdater(ctx, gui)
        receiver = MultiResult4168BReceiver()
        setattr(receiver, 'actions', 1)
        setattr(receiver, 'rbank_ch_enable', 7)
        FRM.setReceiver(receiver)
        FRM.setUpdater(updater)
        FRM.trigger()
        FRM.start()
        sys.exit(app.exec_())
    except Exception as e:
        print(f"Error: {e}")
    finally:
        FRM.stop()
        kgl.ksoclib.closeDevice()


if __name__ == "__main__":
    main()