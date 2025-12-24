import device_model
import time


import sys

def updateData(dev):
    d = dev.deviceData

    output = (
        "\033[H\033[J"   # 커서 홈 + 화면 클리어 (터미널 고정 출력)
        "가속도 정보 [g]\n"
        f"  AccX : {d['AccX']:8.3f}\n"
        f"  AccY : {d['AccY']:8.3f}\n"
        f"  AccZ : {d['AccZ']:8.3f}\n"
        "\n"
        "각속도 정보 [deg/s]\n"
        f"  GyroX: {d['AsX']:8.3f}\n"
        f"  GyroY: {d['AsY']:8.3f}\n"
        f"  GyroZ: {d['AsZ']:8.3f}\n"
        "\n"
        "자기장 정보 [uT]\n"
        f"  MagX : {d['HX']:8.3f}\n"
        f"  MagY : {d['HY']:8.3f}\n"
        f"  MagZ : {d['HZ']:8.3f}\n"
        "\n"
        "오일러 각 정보 [deg]\n"
        f"  Roll : {d['AngX']:8.3f}\n"
        f"  Pitch: {d['AngY']:8.3f}\n"
        f"  Yaw  : {d['AngZ']:8.3f}\n"
    )

    print(output, end="", flush=True)



if __name__ == "__main__":
    # 拿到设备模型 Get the device model
    device = device_model.DeviceModel("测试设备", "/dev/ttyUSB0", 9600, 0x50, updateData)
    # 开启设备 Turn on the device
    device.openDevice()
    # 开启轮询 Enable loop reading
    device.startLoopRead()

    # 读取寄存器 从0x3a读取1个寄存器 Read Register Read 1 register from 0x3a
    # device.readReg(0x3a, 1)
    # 获得读取结果 Obtaining read results
    # device.get(str(0x3a))

    # 写入寄存器 向0x65写入50 Write a register to 0x65
    # device.writeReg(0x65, 50)
