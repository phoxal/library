#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <thread>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/ColorCamera.hpp"
#include "depthai/pipeline/node/MonoCamera.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"
#include "depthai/pipeline/node/XLinkOut.hpp"

extern "C" {

struct OakStreamCallbacks {
    int (*open)(void* state, bool operating);
    bool (*keep_running)(void* state);
    bool (*frame)(void* state,
                  bool rgb,
                  std::uint16_t width,
                  std::uint16_t height,
                  const double* intrinsics,
                  const std::uint8_t* pixels,
                  std::size_t bytes,
                  std::uint64_t capture_age_ns);
};

// Runs on the Provider's worker. Hardware grants stay on Studio's callback thread.
int phoxal_oak_stream(const OakStreamCallbacks* callbacks, void* state) noexcept {
    try {
        constexpr int width = 640;
        constexpr int height = 360;
        constexpr float fps = 30;
        constexpr auto colorSocket = dai::CameraBoardSocket::CAM_A;

        dai::Pipeline pipeline;
        auto color = pipeline.create<dai::node::ColorCamera>();
        color->setBoardSocket(colorSocket);
        color->setResolution(dai::ColorCameraProperties::SensorResolution::THE_1080_P);
        color->setFps(fps);
        color->setPreviewSize(width, height);
        color->setPreviewKeepAspectRatio(true);
        color->setInterleaved(true);
        color->setColorOrder(dai::ColorCameraProperties::ColorOrder::RGB);

        auto left = pipeline.create<dai::node::MonoCamera>();
        left->setBoardSocket(dai::CameraBoardSocket::CAM_B);
        left->setResolution(dai::MonoCameraProperties::SensorResolution::THE_400_P);
        left->setFps(fps);
        auto right = pipeline.create<dai::node::MonoCamera>();
        right->setBoardSocket(dai::CameraBoardSocket::CAM_C);
        right->setResolution(dai::MonoCameraProperties::SensorResolution::THE_400_P);
        right->setFps(fps);
        auto stereo = pipeline.create<dai::node::StereoDepth>();
        stereo->setDefaultProfilePreset(dai::node::StereoDepth::PresetMode::DEFAULT);
        stereo->setLeftRightCheck(true);
        stereo->setSubpixel(true);
        stereo->setDepthAlign(colorSocket);
        stereo->setOutputSize(width, height);
        left->out.link(stereo->left);
        right->out.link(stereo->right);

        auto rgb = pipeline.create<dai::node::XLinkOut>();
        rgb->setStreamName("rgb");
        rgb->input.setQueueSize(1);
        rgb->input.setBlocking(false);
        color->preview.link(rgb->input);
        auto depth = pipeline.create<dai::node::XLinkOut>();
        depth->setStreamName("depth");
        depth->input.setQueueSize(1);
        depth->input.setBlocking(false);
        stereo->depth.link(depth->input);

        dai::Device device(pipeline, dai::UsbSpeed::SUPER, [&](XLinkDeviceState_t phase) {
            return callbacks->open(state, phase == X_LINK_BOOTED);
        });
        const auto calibration = device.readCalibration();
        const auto matrix = calibration.getCameraIntrinsics(colorSocket, width, height);
        const std::array<double, 4> intrinsics{matrix.at(0).at(0), matrix.at(1).at(1), matrix.at(0).at(2), matrix.at(1).at(2)};
        const auto rgbQueue = device.getOutputQueue("rgb", 1, false);
        const auto depthQueue = device.getOutputQueue("depth", 1, false);
        const auto publish = [&](const std::shared_ptr<dai::ImgFrame>& image, bool isRgb) {
            if(!image) return true;
            const auto format = isRgb ? dai::ImgFrame::Type::RGB888i : dai::ImgFrame::Type::RAW16;
            if(image->getType() != format || image->getWidth() != width || image->getHeight() != height) return false;
            const auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - image->getTimestamp()).count();
            if(age < 0) return true;
            const auto& data = image->getData();
            return callbacks->frame(state, isRgb, width, height, intrinsics.data(), data.data(), data.size(), static_cast<std::uint64_t>(age));
        };
        while(callbacks->keep_running(state)) {
            if(device.isClosed()) return 2;
            if(!publish(rgbQueue->tryGet<dai::ImgFrame>(), true) || !publish(depthQueue->tryGet<dai::ImgFrame>(), false)) return 3;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return 0;
    } catch (const std::exception&) {
        return 1;
    } catch (...) {
        return 4;
    }
}

} // extern "C"
