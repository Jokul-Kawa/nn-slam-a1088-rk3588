/**
 * @file carina_ft60.h
 * @brief Pure C API for FT60 VIO device
 * 
 * This header provides a pure C interface for the FT60 (FTDI USB3) 
 * visual-inertial tracking device. No C++ features are used.
 * 
 * @note All callbacks receive a user_data pointer for context passing.
 * 
 * @thread_safety All functions in this API are thread-safe.
 */

#ifndef CARINA_VIO_CARINA_FT60_H
#define CARINA_VIO_CARINA_FT60_H

#include <stdint.h>
#include <stddef.h>

#ifndef _MSC_VER
#define CARINA_FT60_EXPORT __attribute__((visibility("default")))
#else
#define CARINA_FT60_EXPORT __declspec(dllexport)
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief C callback type for pose data
 * @param pose      32 floats: 0-15=TWB matrix, 16-18=velocity, etc.
 * @param timestamp Timestamp in monotonic time (seconds)
 * @param user_data User-provided context pointer
 */
typedef void (*CarinaFt60PoseCallBackType)(float* pose, double timestamp, void* user_data);

/**
 * @brief C callback type for vsync events
 * @param timestamp VSync timestamp in monotonic time (seconds)
 * @param user_data User-provided context pointer
 */
typedef void (*CarinaFt60VsyncCallBackType)(double timestamp, void* user_data);

/**
 * @brief C callback type for IMU data
 * @param imu       6 floats: 0-2=acceleration (m/s^2), 3-5=gyro (rad/s)
 * @param timestamp Timestamp in monotonic time (seconds)
 * @param user_data User-provided context pointer
 */
typedef void (*CarinaFt60ImuCallBackType)(float* imu, double timestamp, void* user_data);

/**
 * @brief C callback type for camera images
 * @param left_img  Left camera image data (grayscale, row-major)
 * @param right_img Right camera image data (grayscale, row-major)
 * @param timestamp Image timestamp in monotonic time (seconds)
 * @param w         Image width in pixels
 * @param h         Image height in pixels
 * @param user_data User-provided context pointer
 * 
 * @note Image data is valid only during the callback execution.
 *       Copy the data if needed for later use.
 */
typedef void (*CarinaFt60CameraCallBackType)(char* left_img, char* right_img, 
                                              double timestamp, int w, int h, 
                                              void* user_data);

/**
 * @brief Initialize FT60 VIO system
 * 
 * @param custom_config   YAML configuration as null-terminated C string
 * @param vocab_file_path Path to ORB vocabulary file (null-terminated)
 * @param file_descriptor USB device file descriptor, or -1 for auto-detection
 * @param bus_num         USB bus number, or -1 for auto-detection
 * @param dev_addr        USB device address, or -1 for auto-detection
 * 
 * @return 0 on success, negative error code on failure
 * @see carina_error.h for error code definitions
 */
CARINA_FT60_EXPORT int carina_ft60_init(const char* custom_config,
                                        const char* vocab_file_path,
                                        int file_descriptor,
                                        int bus_num, 
                                        int dev_addr);

/**
 * @brief Start VIO processing with C callbacks
 * 
 * @param pose_callback   Called with pose updates (32 floats)
 * @param vsync_callback  Called on vsync events
 * @param imu_callback    Called with IMU data (6 floats)
 * @param img_callback    Called with stereo camera images
 * @param user_data       Context pointer passed to all callbacks
 * 
 * @return 0 on success, negative error code on failure
 * 
 * @note Callbacks are called from internal worker threads. The implementation
 *       must be thread-safe. Image/pose data is valid only during the callback.
 */
CARINA_FT60_EXPORT int carina_ft60_start(CarinaFt60PoseCallBackType pose_callback,
                                         CarinaFt60VsyncCallBackType vsync_callback,
                                         CarinaFt60ImuCallBackType imu_callback,
                                         CarinaFt60CameraCallBackType img_callback,
                                         void* user_data);

/**
 * @brief Stop VIO processing
 * 
 * @return 0 on success, negative error code on failure
 */
CARINA_FT60_EXPORT int carina_ft60_stop(void);

/**
 * @brief Release all resources and cleanup
 * 
 * @return 0 on success, negative error code on failure
 * @note After calling this, carina_ft60_init() must be called again before
 *       using any other API functions.
 */
CARINA_FT60_EXPORT int carina_ft60_release(void);

/**
 * @brief Pause VIO processing
 * 
 * @return 0 on success, negative error code on failure
 * @note Callbacks will not be called while paused.
 */
CARINA_FT60_EXPORT int carina_ft60_pause(void);

/**
 * @brief Resume VIO processing
 * 
 * @return 0 on success, negative error code on failure
 */
CARINA_FT60_EXPORT int carina_ft60_resume(void);

/**
 * @brief Get device serial number
 * 
 * @param sn        Output pointer to C string. 
 *                  Caller must free with carina_ft60_free_string().
 * @param max_len   Maximum length to allocate (including null terminator)
 * 
 * @return Length of serial number (excluding null terminator) on success,
 *         negative error code on failure
 * 
 * @note The returned string must be freed using carina_ft60_free_string()
 *       to avoid memory leaks.
 * @see carina_ft60_free_string
 */
CARINA_FT60_EXPORT int carina_ft60_get_sn(char** sn, size_t max_len);

/**
 * @brief Get camera parameters
 * 
 * @param cam_param Output pointer to C string containing YAML camera parameters.
 *                  Caller must free with carina_ft60_free_string().
 * @param max_len   Maximum length to allocate (including null terminator)
 * 
 * @return Length of parameter string (excluding null terminator) on success,
 *         negative error code on failure
 * 
 * @note The returned string must be freed using carina_ft60_free_string()
 *       to avoid memory leaks.
 * @see carina_ft60_free_string
 */
CARINA_FT60_EXPORT int carina_ft60_get_cam_param(char** cam_param, size_t max_len);

/**
 * @brief Free a string allocated by the API
 * 
 * @param str Pointer to string allocated by carina_ft60_get_sn() or
 *            carina_ft60_get_cam_param()
 * 
 * @note This function must be called to free strings returned by the API
 *       to prevent memory leaks. Passing nullptr is safe and has no effect.
 */
CARINA_FT60_EXPORT void carina_ft60_free_string(char* str);

/**
 * @brief Get current IMU-predicted pose
 * 
 * @param pose          Output buffer for 16 floats (4x4 transformation matrix,
 *                      column-major order)
 * @param predicttime   Time to predict to (monotonic time in seconds)
 * 
 * @return 0 on success, negative error code on failure
 * 
 * @note The pose matrix is in column-major order (OpenGL-style).
 *       Index mapping: [0]=m00, [4]=m01, [8]=m02, [12]=m03, etc.
 */
CARINA_FT60_EXPORT int carina_ft60_get_imu_pose(float* pose, double predicttime);

#ifdef __cplusplus
}
#endif

#endif /* CARINA_VIO_CARINA_FT60_H */
