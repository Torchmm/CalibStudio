#include "ImportWizard.hpp"
namespace studio {
using namespace mono;
namespace {
QByteArray runTool(QString name, QStringList args, Job &job) {
    QString exe = QStandardPaths::findExecutable(name);
    if (exe.isEmpty())
        throw std::invalid_argument("需要在 PATH 安装 ffmpeg 和 ffprobe");
    QProcess process;
    process.start(exe, args);
    if (!process.waitForStarted(5000))
        throw std::invalid_argument("无法启动视频工具");
    QElapsedTimer timer;
    timer.start();
    while (!process.waitForFinished(100)) {
        if (job.cancel || timer.elapsed() > 300000 || process.state() == QProcess::NotRunning) {
            process.kill();
            process.waitForFinished();
            job.check();
            throw std::invalid_argument("视频提帧超时或异常退出");
        }
    }
    if (process.exitStatus() != QProcess::NormalExit || process.exitCode() != 0)
        throw std::invalid_argument("视频流解码失败");
    return process.readAllStandardOutput();
}
} // namespace
void extractVideo(J &catalog, const QString &root, Job &job) {
    auto &files = catalog.at("files");
    J frames = J::array();
    int index = 0;
    for (auto &video : files) {
        if (video.at("kind") != "video" || video.at("problem") != "")
            continue;
        try {
            if (root.isEmpty())
                throw std::invalid_argument("无法创建提帧目录");
            auto path = QString::fromStdString(video.at("path").get<string>());
            job.check("读取视频时间戳 " + video.at("path").get<string>());
            QStringList args = {"-v", "error", "-protocol_whitelist", "file"};
            QStringList probe = args;
            probe << "-select_streams" << "v:0" << "-show_entries"
                  << "stream=width,height,codec_name,time_base:frame=best_effort_timestamp_time,pts"
                  << "-read_intervals" << "%+#2001" << "-of" << "json" << path;
            auto info = J::parse(runTool("ffprobe", probe, job).toStdString());
            auto &stream = info.at("streams").at(0);
            auto &timeline = info.at("frames");
            int w = stream.at("width"), h = stream.at("height");
            if (timeline.empty() || timeline.size() > 2000 || w <= 0 || h <= 0 ||
                double(w) * h * timeline.size() > 2e9)
                throw std::invalid_argument("请先截取短片（上限 2000 帧、20 亿像素）");
            auto folder = root + "/" + QString::number(index++);
            if (!QDir().mkpath(folder))
                throw std::invalid_argument("无法创建提帧目录");
            job.check("视频提帧 · " + std::to_string(timeline.size()));
            runTool("ffmpeg",
                    args << "-nostdin" << "-xerror" << "-noautorotate" << "-i" << path << "-map" << "0:v:0"
                         << "-fps_mode" << "passthrough" << "-frames:v"
                         << QString::number(timeline.size() + 1) << folder + "/f%06d.png",
                    job);
            auto rows = scanInputs({fs::u8path(folder.toStdString())}, job).at("files");
            if (rows.size() != timeline.size())
                throw std::invalid_argument("提帧与时间戳数量不符，请截取短片再试");
            if (hashFile(fs::u8path(path.toStdString()), job) != video.at("hash"))
                throw std::invalid_argument("提帧期间视频发生变化");
            for (size_t i = 0; i < rows.size(); ++i) {
                auto &row = rows.at(i);
                row["channel"] = video.at("channel");
                row["video"] = video.at("path");
                row["sequence"] = i;
                row["time_base"] = stream.at("time_base");
                row["pts"] = timeline.at(i).value("pts", J(nullptr));
                row["pts_seconds"] = timeline.at(i).value("best_effort_timestamp_time", J(nullptr));
                if (!row.at("pts").is_null())
                    row["time_source"] = "presentation";
            }
            video["size"] = {w, h};
            video["encoding"] = stream.at("codec_name");
            video["frames"] = rows.size();
            frames.insert(frames.end(), rows.begin(), rows.end());
        } catch (const std::invalid_argument &e) {
            video["problem"] = e.what();
        } catch (const std::exception &) {
            video["problem"] = "视频元数据无效";
        }
    }
    files.insert(files.end(), frames.begin(), frames.end());
}
} // namespace studio
