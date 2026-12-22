#include "Recorder.hpp"
#ifdef _WIN32
#include <Windows.h>
#include <dshow.h>
#include <wrl/client.h>
#else
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif
namespace studio::capture {
J devices() {
    J rows = J::array();
#ifdef _WIN32
    using Microsoft::WRL::ComPtr;
    HRESULT init = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    struct Close {
        bool active;
        ~Close() {
            if (active)
                CoUninitialize();
        }
    } close{SUCCEEDED(init)};
    ComPtr<ICreateDevEnum> registry;
    ComPtr<IEnumMoniker> it;
    if (FAILED(
            CoCreateInstance(CLSID_SystemDeviceEnum, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&registry))))
        throw std::runtime_error("DirectShow enumeration unavailable");
    auto hr = registry->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &it, 0);
    if (FAILED(hr))
        throw std::runtime_error("cannot enumerate video inputs");
    if (hr == S_OK)
        for (int index = 0;; index++) {
            ComPtr<IMoniker> item;
            if (it->Next(1, &item, nullptr) != S_OK)
                break;
            ComPtr<IPropertyBag> props;
            if (FAILED(item->BindToStorage(nullptr, nullptr, IID_PPV_ARGS(&props))))
                continue;
            auto value = [&](const wchar_t *k) {
                VARIANT v;
                VariantInit(&v);
                string s;
                if (SUCCEEDED(props->Read(k, &v, nullptr)) && v.vt == VT_BSTR && v.bstrVal)
                    s = fs::path(v.bstrVal).u8string();
                VariantClear(&v);
                return s;
            };
            auto id = value(L"DevicePath");
            auto label = value(L"FriendlyName");
            if (id.empty())
                continue;
            string serial;
            auto a = id.find('#'), b = id.find('#', a + 1), c = id.find('#', b + 1);
            if (a != string::npos && b != string::npos && c != string::npos) {
                auto instance = id.substr(b + 1, c - b - 1);
                if (instance.find('&') == string::npos)
                    serial = instance;
            }
            rows.push_back({{"id", digest(id)},
                            {"serial", serial},
                            {"label", label},
                            {"device", index},
                            {"backend", "dshow"}});
        }
#else
    auto root = fs::path("/dev/v4l/by-id");
    std::map<fs::path, fs::path> aliases;
    if (fs::is_directory(root))
        for (auto &r : fs::directory_iterator(root)) {
            std::error_code ec;
            auto p = fs::canonical(r.path(), ec);
            if (!ec)
                aliases[p] = r.path();
        }
    for (auto &r : fs::directory_iterator("/dev")) {
        auto p = r.path();
        if (p.filename().string().rfind("video", 0) != 0)
            continue;
        int fd = open(p.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
            continue;
        v4l2_capability cap{};
        bool ok = ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0;
        close(fd);
        auto flags = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
        if (!ok || !(flags & (V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_VIDEO_CAPTURE_MPLANE)))
            continue;
        auto key = aliases.count(p) ? aliases.at(p) : p;
        string serial;
        auto parent = fs::path("/sys/class/video4linux") / p.filename() / "device";
        std::error_code ec;
        parent = fs::canonical(parent, ec);
        for (int i = 0; !ec && i < 5 && serial.empty(); i++, parent = parent.parent_path()) {
            std::ifstream in(parent / "serial");
            std::getline(in, serial);
        }
        auto bus = string(reinterpret_cast<char *>(cap.bus_info));
        auto label = string(reinterpret_cast<char *>(cap.card));
        rows.push_back({{"id", digest(aliases.count(p) ? key.string() : bus + ":" + p.string())},
                        {"serial", serial},
                        {"label", label},
                        {"device", key.string()},
                        {"backend", "v4l2"}});
    }
#endif
    return {{"task", "devices"},
            {"devices", rows},
            {"camera_controls", "probe on explicit open"},
            {"synchronization", "unknown"}};
}
} // namespace studio::capture
