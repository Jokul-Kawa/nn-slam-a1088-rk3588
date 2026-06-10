# A1088 实时双目画面预览

## 目标

只打开 A1088 的实时左右目灰度画面，用来确认视频流是否正常。这个流程不跑
COLMAP，不生成点云，不做 AprilTag 检测，也不做尺度校准。

## 数据来源

A1088 不是通过 `/dev/video*` 直接取普通摄像头视频流。当前代码通过 SDK 的
`carina_a1088_start()` 注册 camera callback，SDK 在内部线程里把图像帧推给
callback。

SDK 头文件里的图像 callback 签名：

```cpp
typedef void (*CarinaA1088CameraCallBackType)(
    char *img0,
    char *img1,
    char *img2,
    char *img3,
    double timestamp,
    int w,
    int h,
    void *user_data);
```

含义：

- `img0`：Camera 0 灰度图，当前项目按左目显示。
- `img1`：Camera 1 灰度图，当前项目按右目显示。
- `img2`、`img3`：额外相机流，可能为空。
- `timestamp`：SDK 时间戳。
- `w`、`h`：图像宽高。
- 每张图是 `w * h` 字节的 `uint8` 灰度图。

注意：SDK 传进 callback 的指针只在 callback 执行期间有效，必须立刻复制，不能保存原指针。

## 已有实现位置

核心代码已经在项目里实现好了。

图像 callback 复制 SDK 图像：

```text
cpp/a1088_capture/src/callback_state.cpp
```

关键函数：

```cpp
void camera_callback(char *img0, char *img1, char *img2, char *img3,
                     double timestamp, int width, int height, void *user_data)
```

实时预览窗口：

```text
cpp/a1088_capture/src/a1088_capture.cpp
```

关键函数：

```cpp
void show_preview_frame(const a1088_capture::ImagePacket &image)
void preview_loop(...)
```

注册 SDK callback 的位置：

```cpp
sdk.start(
    a1088_capture::pose_callback,
    a1088_capture::vsync_callback,
    a1088_capture::imu_callback,
    a1088_capture::camera_callback,
    a1088_capture::points_callback,
    a1088_capture::event_callback,
    &state);
```

## 构建

如果还没构建，先运行：

```bash
cd /home/linux-2004/colmap_room_info
cmake -S cpp -B build/a1088_capture
cmake --build build/a1088_capture -j2
```

生成的预览程序是：

```text
build/a1088_capture/a1088_capture/a1088_capture
```

## 打开实时双目画面

运行：

```bash
cd /home/linux-2004/colmap_room_info

export A1088_RUNTIME_PATH=carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:/home/linux-2004/ORB-SLAM2/deps/pangolin-compat:/home/linux-2004/ORB-SLAM2/deps/Pangolin-build

rm -rf /tmp/a1088_live_preview
LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" \
build/a1088_capture/a1088_capture/a1088_capture \
  --output /tmp/a1088_live_preview \
  --duration-seconds 3600 \
  --show-preview \
  --preview-fps 30 \
  --image-fps 1
```

运行后会打开两个 OpenCV 窗口：

```text
A1088 left live
A1088 right live
```

停止方式：

- 在预览窗口按 `q`。
- 或按 `Esc`。
- 或在终端按 `Ctrl-C`。

## 参数说明

- `--show-preview`：打开实时预览窗口。
- `--preview-fps 30`：预览窗口最多按 30 fps 刷新。
- `--duration-seconds 3600`：最长运行 1 小时。
- `--image-fps 1`：每秒只写一对左右目图像到磁盘，避免只看预览时大量写盘。
- `--output /tmp/a1088_live_preview`：预览同时仍会生成一份采集数据集，便于事后检查。

如果只想短时间检查，把时长改成 10 秒：

```bash
LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" \
build/a1088_capture/a1088_capture/a1088_capture \
  --output /tmp/a1088_live_preview \
  --duration-seconds 10 \
  --show-preview \
  --preview-fps 30 \
  --image-fps 1
```

## 验证是否真的拿到图像

程序运行时终端会周期输出计数，例如：

```text
images=120 pose=120 imu=600 vsync=120 queue=0 dropped=0
```

重点看：

- `images` 持续增长：说明 SDK 正在推图像帧。
- `dropped=0`：说明队列没有丢数据。
- OpenCV 窗口有画面：说明 `img0/img1` 已经被显示出来。

运行后也可以检查写盘结果：

```bash
find /tmp/a1088_live_preview/images_left_raw -type f | head
find /tmp/a1088_live_preview/images_right_raw -type f | head
tail -n 20 /tmp/a1088_live_preview/metadata/write_health.csv
```

## 常见问题

### `dlopen libcarina_vio.so failed`

运行库路径没配好。确认使用了：

```bash
export A1088_RUNTIME_PATH=carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:/home/linux-2004/ORB-SLAM2/deps/pangolin-compat:/home/linux-2004/ORB-SLAM2/deps/Pangolin-build
LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" ...
```

### `carina_a1088_init failed: -1`

SDK 初始化失败。优先检查：

- A1088 是否已经插好。
- USB 权限和 udev 规则是否生效。
- 是否有其他 A1088 demo 或采集程序占用设备。
- `custom_config.yaml` 和 `database.bin` 是否使用 x86_64 SDK 目录下的文件。

对应文件：

```text
carina_SDK_2.5.13/Ubuntu20.04/x86_64/custom_config.yaml
carina_SDK_2.5.13/Ubuntu20.04/x86_64/database.bin
```

### 窗口没有弹出来

确认当前终端有图形界面环境：

```bash
echo "$DISPLAY"
```

正常情况下应类似：

```text
:0
```

如果通过 SSH 运行，需要 X11 转发或在本机桌面终端运行。

### 左右画面可能反了

当前代码把 `img0` 当左目、`img1` 当右目显示。这和 SDK demo 的命名一致，但最终采集前仍要用手遮挡单侧镜头实测确认左右顺序和方向。

## 最小代码逻辑

如果后续只想写一个更小的独立预览程序，核心就是：

```cpp
void camera_callback(char *img0, char *img1, char *img2, char *img3,
                     double timestamp, int width, int height, void *user_data) {
  if (img0 != nullptr) {
    cv::Mat left(height, width, CV_8UC1);
    std::memcpy(left.data, img0, width * height);
    cv::imshow("left", left);
  }

  if (img1 != nullptr) {
    cv::Mat right(height, width, CV_8UC1);
    std::memcpy(right.data, img1, width * height);
    cv::imshow("right", right);
  }

  cv::waitKey(1);
}
```

实际生产代码不要在 SDK callback 里直接 `imshow`。当前项目的做法更稳：callback 只复制数据并入队，预览线程再显示画面。
