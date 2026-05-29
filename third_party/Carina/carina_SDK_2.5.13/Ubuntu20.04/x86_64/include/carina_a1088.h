/**
 * @file carina_a1088.h
 * @brief C API for A1088 VIO device
 * 
 * This header provides a pure C interface for the Carina A1088 visual-inertial
 * tracking device. It supports device initialization, data streaming via callbacks,
 * and pose queries.
 * 
 * @note This is a C-compatible API. For C++ projects, you may also use carina.h
 *       which provides a more modern C++ interface.
 * 
 * @thread_safety All functions in this API are thread-safe.
 * 
 * @warning Callback data lifetime: All pointers passed to callbacks point to
 *          internal SDK memory that is valid ONLY for the duration of the
 *          callback. Users must copy data if needed beyond the callback scope.
 */

//
// Created by robot on 23-10-20.
//

#ifndef CARINA_VIO_CARINA_A1088_H
#define CARINA_VIO_CARINA_A1088_H

#ifndef _MSC_VER
#define CARINA_A1088_EXPORT __attribute__((visibility("default")))
#else
#define CARINA_A1088_EXPORT __declspec(dllexport)
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief ORB feature point representation
 * 
 * Used in the points callback to provide extracted features for each camera.
 */
struct carina_orb_point {
    int octave;           ///< Image pyramid level
    float angle;          ///< Feature orientation in degrees
    float response;       ///< Feature strength/respons
    float x;              ///< X coordinate in image
    float y;              ///< Y coordinate in image
    unsigned char desc[32];  ///< ORB descriptor (256 bits)
    unsigned int id;      ///< Unique feature ID
};

/**
 * @brief Lucas-Kanade feature point representation
 * 
 * Simpler point type used for optical flow tracking.
 */
struct carina_lk_point {
    float x;              ///< X coordinate in image
    float y;              ///< Y coordinate in image
    unsigned int id;      ///< Unique feature ID
};

/**
 * @brief Feature points structure passed to the points callback
 * 
 * @warning The pointers in this structure (points_lk, points_orb) point to
 *          internal SDK memory arrays. They are valid ONLY during the callback
 *          execution. Users must NOT store these pointers or modify the data.
 *          Copy the data if needed for later use.
 * 
 * @note points_lk[i] is an array of carina_lk_point with size points_lk_cols[i]
 *       for camera i (i=0..3). Same for points_orb.
 */
struct carina_points {
    struct carina_lk_point **points_lk;    ///< Array of LK point arrays (one per camera)
    struct carina_orb_point **points_orb;  ///< Array of ORB point arrays (one per camera)
    int points_lk_rows;                    ///< Number of cameras with LK points
    int points_lk_cols[4];                 ///< Number of LK points per camera
    int points_orb_rows;                   ///< Number of cameras with ORB points
    int points_orb_cols[4];                ///< Number of ORB points per camera
};

/* Callback type definitions */

/**
 * @brief Pose callback signature
 * 
 * @param pose      32 floats: 0-15=TWB matrix, 16-18=velocity, 22-24=bg, 25-27=ba
 * @param timestamp Timestamp in monotonic time (seconds)
 * @param user_data User data pointer passed to carina_a1088_start()
 */
typedef void (*CarinaA1088PoseCallBackType)(float *, double, void*);

/**
 * @brief VSync callback signature
 * 
 * @param timestamp VSync timestamp in monotonic time
 * @param user_data User data pointer passed to carina_a1088_start()
 */
typedef void (*CarinaA1088VsyncCallBackType)(double, void*);

/**
 * @brief IMU callback signature
 * 
 * @param imu_data  6 floats: 0-2=acceleration (m/s^2), 3-5=gyro (rad/s)
 * @param timestamp Timestamp in monotonic time
 * @param user_data User data pointer passed to carina_a1088_start()
 */
typedef void (*CarinaA1088ImuCallBackType)(float *, double, void*);

/**
 * @brief Camera image callback signature
 * 
 * @param img0      Camera 0 image data (grayscale)
 * @param img1      Camera 1 image data (grayscale)
 * @param img2      Camera 2 image data (may be NULL)
 * @param img3      Camera 3 image data (may be NULL)
 * @param timestamp Image timestamp in monotonic time
 * @param w         Image width
 * @param h         Image height
 * @param user_data User data pointer passed to carina_a1088_start()
 * 
 * @warning The image data pointers point to internal SDK buffers. They are
 *          valid ONLY during the callback. Do NOT modify the data or store
 *          the pointers. Copy the image data if needed.
 */
typedef void (*CarinaA1088CameraCallBackType)(char *, char *,
                                              char *, char *,
                                              double, int w, int h, void*);

/**
 * @brief Feature points callback signature
 * 
 * @param points    Feature points structure (see carina_points documentation)
 * @param timestamp Timestamp in monotonic time
 * @param user_data User data pointer passed to carina_a1088_start()
 * 
 * @warning The points structure and all its internal pointers are valid ONLY
 *          during the callback. Copy data if needed for later use.
 */
typedef void (*CarinaA1088PointsCallBackType)(struct carina_points *, double, void*);

/**
 * @brief Event callback signature
 * 
 * @param event     Event code (device-specific)
 * @param user_data User data pointer passed to carina_a1088_start()
 */
typedef void (*CarinaA1088EventCallBackType)(unsigned char, void*);

/**
 * @brief HMD suspend/wakeup callback signature
 * 
 * @param state     0=suspend, 1=wakeup
 * @param user_data User data pointer passed to carina_a1088_set_hmd_state_callback()
 */
typedef void (*CarinaA1088SuspendCallBackType)(int, void*);

/**
 * @brief Initialize the A1088 VIO system
 * 
 * @param custom_config   YAML configuration as a string
 * @param vocab_file_path Path to ORB vocabulary file (database.bin)
 * @param file_descriptor USB device file descriptor, or -1 for auto-detection
 * @param bus_num         USB bus number, or -1 for auto-detection
 * @param dev_addr        USB device address, or -1 for auto-detection
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_init(char *custom_config,
                                          char *vocab_file_path,
                                          int file_descriptor = -1,
                                          int bus_num = -1,
                                          int dev_addr = -1);

/**
 * @brief Initialize with dual A1088 devices
 * 
 * @param custom_config       YAML configuration as a string
 * @param vocab_file_path     Path to ORB vocabulary file
 * @param file_descriptor_main Primary device file descriptor
 * @param bus_num_main         Primary device bus number
 * @param dev_addr_main        Primary device address
 * @param file_descriptor_div  Secondary device file descriptor
 * @param bus_num_div          Secondary device bus number
 * @param dev_addr_div         Secondary device address
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int
carina_double_a1088_init(char *custom_config, char *vocab_file_path,
                         int file_descriptor_main = -1, int bus_num_main = -1,
                         int dev_addr_main = -1, int file_descriptor_div = -1,
                         int bus_num_div = -1, int dev_addr_div = -1);

/**
 * @brief Set HMD suspend/wakeup state callback
 * 
 * @param hmd_state_callback Callback function for suspend/wakeup events
 * @param user_data          User data passed to callback
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_set_hmd_state_callback(CarinaA1088SuspendCallBackType hmd_state_callback, void* user_data);

/**
 * @brief Start VIO processing with callbacks
 * 
 * @param pose_callback   Called with pose updates
 * @param vsync_callback  Called on vsync events
 * @param imu_callback    Called with IMU data
 * @param img_callback    Called with camera images
 * @param points_callback Called with feature points (may be NULL)
 * @param event_callback  Called with system events (may be NULL)
 * @param user_data       User data passed to all callbacks
 * 
 * @return 0 on success, non-zero error code on failure
 * 
 * @note Callbacks are called from internal worker threads. Ensure thread-safety.
 * @warning See individual callback type documentation for data lifetime rules.
 */
CARINA_A1088_EXPORT int
carina_a1088_start(CarinaA1088PoseCallBackType pose_callback,
                   CarinaA1088VsyncCallBackType vsync_callback,
                   CarinaA1088ImuCallBackType imu_callback,
                   CarinaA1088CameraCallBackType img_callback,
                   CarinaA1088PointsCallBackType points_callback,
                   CarinaA1088EventCallBackType event_callback, void* user_data);

/**
 * @brief Stop VIO processing
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_stop();

/**
 * @brief Release all resources
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_release();

/**
 * @brief Pause processing
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_pause();

/**
 * @brief Resume processing
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_resume();

/**
 * @brief Get device serial number
 * 
 * @return Pointer to serial number string, or NULL on failure
 * 
 * @warning The returned pointer points to a static buffer. Subsequent calls
 *          will overwrite the buffer. The caller must NOT free this pointer.
 */
CARINA_A1088_EXPORT char *carina_a1088_get_sn();

/**
 * @brief Get camera parameters
 * 
 * @return Pointer to camera parameter string (YAML format), or NULL on failure
 * 
 * @warning The returned pointer points to a static buffer. Subsequent calls
 *          will overwrite the buffer. The caller must NOT free this pointer.
 */
CARINA_A1088_EXPORT char *carina_a1088_get_cam_param();

/**
 * @brief Get device configuration
 * 
 * @return Pointer to configuration string (YAML format), or NULL on failure
 * 
 * @warning The returned pointer points to a static buffer. Subsequent calls
 *          will overwrite the buffer. The caller must NOT free this pointer.
 */
CARINA_A1088_EXPORT char *carina_a1088_get_config();

/**
 * @brief Get decrypted configuration
 * 
 * @param pass Password for decryption
 * 
 * @return Pointer to decrypted configuration, or NULL on failure
 * 
 * @warning The returned pointer points to a static buffer. Subsequent calls
 *          will overwrite the buffer. The caller must NOT free this pointer.
 */
CARINA_A1088_EXPORT char* carina_a1088_get_config_des(const char* pass);

/**
 * @brief Get current IMU-predicted pose
 * 
 * @param pose         Output buffer for 16 floats (4x4 transformation matrix)
 * @param predicttime  Time to predict to (monotonic time)
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_get_imu_pose(float *pose,
                                                  double predicttime);

/**
 * @brief Get current OpenGL pose with prediction
 * 
 * @param pose         Output buffer for 32 floats (see CarinaA1088PoseCallBackType)
 * @param predicttime  Time to predict to
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_get_gl_pose(float *pose, double predicttime);

/**
 * @brief Send custom data to device via USB
 * 
 * Requires the USB interface to be initialized.
 * 
 * @param wdata Data to write
 * @param ilen  Data length: USB2.0 max 512 bytes, USB3.0 max 1024 bytes
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_send_custom_data(const char *wdata,
                                                      int ilen);

/**
 * @brief Read custom data from device via USB
 * 
 * @param ilen Number of bytes to read (min: 32, max: 512 for USB2.0, 1024 for USB3.0)
 * 
 * @return Pointer to read data, or NULL on failure
 * 
 * @warning The returned pointer points to a static buffer. Subsequent calls
 *          will overwrite the buffer. The caller must NOT free this pointer.
 */
CARINA_A1088_EXPORT char *carina_a1088_read_custom_data(int ilen);

/**
 * @brief Switch display mode
 * 
 * @param imode 0=2D mode, 1=3D mode
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_switch_display_mode(const unsigned char imode);

/**
 * @brief Reset the pose to origin
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_reset_pose();

/**
 * @brief Get SDK version string
 * 
 * @return Pointer to version string
 * 
 * @warning The returned pointer points to a static buffer that is allocated
 *          once and never freed. The caller must NOT free this pointer.
 */
CARINA_A1088_EXPORT char *carina_a1088_get_sdk_version();

/**
 * @brief Get device firmware version
 * 
 * @return Pointer to firmware version string
 * 
 * @warning The returned pointer points to a static buffer that is allocated
 *          once and never freed. The caller must NOT free this pointer.
 */
CARINA_A1088_EXPORT char *carina_a1088_get_firmware_version();

/**
 * @brief Set low power mode
 * 
 * @param b_low_power true to enable low power mode, false for normal mode
 * 
 * @return 0 on success, non-zero error code on failure
 */
CARINA_A1088_EXPORT int carina_a1088_set_low_power_mode(const bool &b_low_power);

/**
 * @brief Check if device is connected (Yaoyu devices only)
 * 
 * @return true if connected, false otherwise
 */
CARINA_A1088_EXPORT bool carina_a1088_is_device_connect();

/**
 * @brief Set display brightness level
 * 
 * @param ilevel Brightness level (0-4)
 * 
 * @return 0 on success, 1 on failure
 */
CARINA_A1088_EXPORT int carina_a1088_set_display_level(unsigned char ilevel);

/**
 * @brief Set static check time
 * 
 * @param time Check time in seconds
 * 
 * @return 0 on success, 1 on failure
 */
CARINA_A1088_EXPORT int carina_a1088_set_static_check_time(const float &time);

/**
 * @brief Check if loop closure occurred in mapping mode
 * 
 * @return true if loop was successfully closed, false otherwise
 */
CARINA_A1088_EXPORT bool carina_a1088_check_loop_state();

#ifdef __cplusplus
}
#endif
#endif // CARINA_VIO_CARINA_A1088_H
