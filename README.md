# RSP1 ADS-B

这是给 SDRplay RSP1 写的 ADS-B 接收程序。装好官方 API、插上设备以后，可以收 1090 MHz 上的飞机报文，看到呼号、高度、速度、航向和位置。

当前版本是 v1.0。窗口左边是飞机列表，右边是位置图。打开后浏览器会进地图页。菜单里能切中文和英文，按钮能把高度、速度在英尺/节和米、公里/小时之间换过来。

## 准备

- Windows 7 / 10 / 11，64 位
- Python 3.8 或更新
- 已安装 SDRplay 官方 API
- RSP1，以及 1090 MHz 天线

这里只有接收程序，没有 SDRplay 的驱动、API、SDRuno 或 SDR#。这些请到 SDRplay 官网自己装。

天线尽量放到室外，竖着放，效果会好很多。

## 安装

```bat
python -m pip install -r requirements.txt
```

只装依赖的话：

```bat
python -m pip install numpy
```

## 运行

图形界面：

```bat
python rsp1_adsb_gui.py
```

也可以直接双击 `run_gui.bat`。

先检查解码是否正常，不用打开设备：

```bat
python rsp1_adsb.py --self-test
```

命令行接收：

```bat
python rsp1_adsb.py
```

界面起来以后，地图地址是：

```text
http://127.0.0.1:8766/
```

## 使用时注意

呼号和高度往往先出来，经纬度要再等一会儿。位置是偶帧和奇帧拼出来的，只收到其中一帧时，列表里会显示缺帧。

RSP1 同一时间只能给一个软件用。SDRuno、SDR# 或者其他占用设备的程序先关掉。

界面上的增益衰减，数字越大越不灵敏。程序运行时会按信号强弱自己调一点。

地图页需要联网，底图来自 OpenStreetMap。

本程序只接收飞机公开广播的 ADS-B 信号，使用时请遵守当地无线电规定。

## 许可

MIT
