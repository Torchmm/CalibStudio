#include "CloudViewer.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
using Points = vector<CloudPoint>;
struct Loaded {
    fs::path root;
    std::shared_ptr<const J> report;
    std::shared_ptr<const Points> points;
    QString error;
};
std::shared_ptr<const Points> sample(const fs::path &dir, const J &doc, int scan, int block, Job &token) {
    auto &entry = doc.at("scans").at(scan);
    auto points = std::make_shared<Points>();
    size_t n = entry.at("valid");
    size_t step = std::max<size_t>(1, (n + 99999) / 100000);
    for (size_t k = 0; k < entry.at("blocks").size(); ++k) {
        if (block >= 0 && k != size_t(block))
            continue;
        auto part = cloudBlock(dir, doc, scan, k, token);
        if (block >= 0)
            return std::make_shared<Points>(std::move(part));
        // A deterministic pick in each consecutive group avoids aliasing interleaved rings.
        for (size_t i = 0; i < part.size(); i += step) {
            size_t span = std::min(step, part.size() - i);
            size_t pick = uint32_t((i + 123u * k) * 2654435761u + 12345u) % span;
            points->push_back(part[i + pick]);
        }
    }
    return points;
}
QString num(double n) {
    return QString::number(n, 'g', 6);
}
QRgb paletteColor(double t) {
    t = std::clamp(t, 0., 1.);
    QColor a = t < .5 ? QColor("#4763de") : QColor("#29d8d0"),
           b = t < .5 ? QColor("#29d8d0") : QColor("#ffcb68");
    t = t < .5 ? 2 * t : 2 * t - 1;
    return qRgb(int(a.red() * (1 - t) + b.red() * t), int(a.green() * (1 - t) + b.green() * t),
                int(a.blue() * (1 - t) + b.blue() * t));
}
} // namespace
class CloudViewer::View final : public QWidget {
    QPoint last;
    QPointF pan;
    double yaw = 0, pitch = 0, zoom = 1;
    vector<int> ids;
    V center{};
    double radius = 1;

  public:
    std::shared_ptr<const Points> points;
    int mode = 0;
    QLabel *inspect = nullptr;
    void reset() {
        yaw = 0;
        pitch = 0;
        zoom = 1;
        pan = {};
        update();
    }
    void assign(std::shared_ptr<const Points> input) {
        points = std::move(input);
        ids.clear();
        if (points && !points->empty()) {
            auto low = points->front().xyz, high = low;
            for (auto &p : *points)
                for (int j = 0; j < 3; ++j) {
                    low[j] = std::min(low[j], p.xyz[j]);
                    high[j] = std::max(high[j], p.xyz[j]);
                }
            center = (low + high) * .5;
            radius = std::max(cv::norm(high - low) * .5, 1e-9);
        }
        inspect->setText("悬停查看源点编号、坐标、强度、线号和采样时刻");
        reset();
    }
    void mousePressEvent(QMouseEvent *e) override { last = e->pos(); }
    void mouseDoubleClickEvent(QMouseEvent *) override { reset(); }
    void wheelEvent(QWheelEvent *e) override {
        zoom = std::clamp(zoom * std::pow(1.15, e->angleDelta().y() / 120.), .05, 100.);
        update();
    }
    void mouseMoveEvent(QMouseEvent *e) override {
        auto delta = e->pos() - last;
        last = e->pos();
        if (e->buttons() & Qt::RightButton) {
            pan += delta;
            update();
            return;
        }
        if (e->buttons() & Qt::LeftButton) {
            yaw += delta.x() * .008;
            pitch += delta.y() * .008;
            update();
            return;
        }
        if (!points || ids.size() != size_t(width()) * height())
            return;
        int best = -1, distance = 100;
        for (int y = std::max(0, last.y() - 6); y <= std::min(height() - 1, last.y() + 6); ++y)
            for (int x = std::max(0, last.x() - 6); x <= std::min(width() - 1, last.x() + 6); ++x) {
                int index = ids[size_t(y) * width() + x];
                int d = (QPoint(x, y) - last).manhattanLength();
                if (index >= 0 && d < distance) {
                    best = index;
                    distance = d;
                }
            }
        if (best < 0) {
            inspect->setText("悬停查看源点编号、坐标、强度、线号和采样时刻");
            return;
        }
        auto &p = points->at(best);
        inspect->setText(QString("点 %1     (%2, %3, %4) m     ·     距离 %5 m     ·     强度 %6     ·     "
                                 "线号 %7     ·     时刻 %8")
                             .arg(QString::number(p.index), num(p.xyz[0]), num(p.xyz[1]), num(p.xyz[2]),
                                  num(cv::norm(p.xyz)), p.intensity ? num(*p.intensity) : "—",
                                  p.ring ? QString::number(*p.ring) : "—",
                                  p.time ? QString::number(*p.time) + " ns" : "未知"));
    }
    void paintEvent(QPaintEvent *) override {
        QPainter painter(this);
        painter.fillRect(rect(), QColor("#091521"));
        if (!points || points->empty()) {
            painter.setPen(QColor("#a6bed2"));
            painter.drawText(rect(), Qt::AlignCenter, "打开 PCD、XYZ、点表、扫描清单或已保存的 cloud.json");
            return;
        }
        auto view = Pose({pitch, 0, 0}, {}).rot() * Pose({0, yaw, 0}, {}).rot();
        double scale = zoom * .56 * std::min(width(), height()) / radius;
        QImage img(size(), QImage::Format_RGB32);
        img.fill(QColor("#091521"));
        ids.assign(size_t(width()) * height(), -1);
        vector<float> z(ids.size(), -std::numeric_limits<float>::infinity());
        Ns origin = 0;
        for (auto &p : *points)
            if (p.time) {
                origin = *p.time;
                break;
            }
        auto v = [&](const CloudPoint &p) -> std::optional<double> {
            if (mode == 0)
                return cv::norm(p.xyz);
            if (mode == 1)
                return p.intensity;
            if (mode == 2)
                return p.ring;
            if (mode == 3)
                if (p.time) {
                    // Subtract whole seconds and remainder separately, even across clock resets.
                    return double(*p.time / 1000000000 - origin / 1000000000) * 1000 +
                           double(*p.time % 1000000000 - origin % 1000000000) * 1e-6;
                } else
                    return std::nullopt;
            return p.xyz[2];
        };
        double lo = 1e300, hi = -1e300;
        for (auto &p : *points)
            if (auto value = v(p)) {
                lo = std::min(lo, *value);
                hi = std::max(hi, *value);
            }
        for (size_t i = 0; i < points->size(); ++i) {
            auto &p = points->at(i);
            auto d = view * (p.xyz - center);
            int x = int(d[0] * scale + width() * .5 + pan.x()),
                y = int(-d[1] * scale + height() * .5 + pan.y());
            if (x < 0 || x >= width() - 1 || y < 0 || y >= height() - 1)
                continue;
            auto value = v(p);
            QRgb color = value ? paletteColor(hi > lo ? (*value - lo) / (hi - lo) : .5) : qRgb(134, 153, 171);
            for (int r = y; r <= y + 1; ++r)
                for (int c = x; c <= x + 1; ++c) {
                    size_t k = size_t(r) * width() + c;
                    if (d[2] <= z[k])
                        continue;
                    ids[k] = int(i);
                    z[k] = float(d[2]);
                    reinterpret_cast<QRgb *>(img.scanLine(r))[c] = color;
                }
        }
        painter.drawImage(0, 0, img);
        painter.setPen(QColor("#ccdeee"));
        if (hi >= lo) {
            painter.drawText(15, 23, num(lo));
            painter.drawText(260, 23, num(hi));
            for (int k = 0; k < 164; k++) {
                painter.setPen(QColor::fromRgb(paletteColor(k / 163.)));
                painter.drawLine(87 + k, 14, 87 + k, 20);
            }
        } else
            painter.drawText(15, 23, "当前字段缺失，按灰色显示");
        QPointF o(width() - 72, height() - 66);
        for (int j = 0; j < 3; ++j) {
            auto a = o + QPointF(view(0, j) * 40, -view(1, j) * 40);
            painter.setPen(QPen(QColor(j == 0 ? "#ff817a" : j == 1 ? "#62de92" : "#549bff"), 2));
            painter.drawLine(o, a);
            painter.drawText(a + QPointF(4, -3), QString("XYZ").mid(j, 1));
        }
    }
};
CloudViewer::CloudViewer(QWidget *parent) : QDialog(parent) {
    setWindowTitle("LVI   /   点云查看");
    resize(1160, 750);
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(16, 14, 16, 14);
    layout->setSpacing(10);
    auto tools = new QHBoxLayout;
    layout->addLayout(tools);
    auto title = new QLabel("点云查看");
    title->setObjectName("brand");
    tools->addWidget(title);
    scans = new QComboBox;
    scans->setMinimumWidth(152);
    blocks = new QComboBox;
    blocks->setMinimumWidth(130);
    blocks->setObjectName("cloudBlocks");
    color = new QComboBox;
    color->setObjectName("cloudColor");
    color->addItems({"距离  m", "强度", "线号", "相对首个显示点  ms", "Z  m"});
    for (auto w : {scans, blocks, color})
        tools->addWidget(w);
    tools->addStretch();
    auto reset = new QPushButton("复位");
    open = new QPushButton("打开点云…");
    cancel = new QPushButton("取消");
    for (auto w : {reset, open, cancel})
        tools->addWidget(w);
    cancel->hide();
    count = new QLabel;
    count->setTextFormat(Qt::PlainText);
    count->setObjectName("cloudCount");
    count->setStyleSheet("background:#153440;color:#91e4db;padding:9px");
    layout->addWidget(count);
    view = new View;
    view->setMouseTracking(true);
    view->setMinimumHeight(280);
    layout->addWidget(view, 1);
    point = new QLabel;
    point->setTextFormat(Qt::PlainText);
    layout->addWidget(point);
    view->inspect = point;
    status = new QLabel;
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    status->setObjectName("cloudStatus");
    layout->addWidget(status);
    layout->addWidget(new QLabel("左键旋转    /    右键平移    /    滚轮缩放    /    双击复位    ·    "
                                 "分层预览仅用于显示，选择分块可查看完整点"));
    connect(reset, &QPushButton::clicked, this, [this] { view->reset(); });
    connect(color, &QComboBox::currentIndexChanged, this, [this](int i) {
        view->mode = i;
        view->update();
    });
    connect(scans, &QComboBox::currentIndexChanged, this, [this] {
        QSignalBlocker guard(blocks);
        blocks->setCurrentIndex(0);
        refresh();
    });
    connect(blocks, &QComboBox::currentIndexChanged, this, [this] { refresh(); });
    connect(cancel, &QPushButton::clicked, this, [this] {
        if (job)
            job->cancel = true;
    });
    connect(open, &QPushButton::clicked, this, [this] {
        auto file =
            QFileDialog::getOpenFileName(this, "点云或扫描清单", {}, "点云 (*.pcd *.xyz *.txt *.json *.csv)");
        if (file.isEmpty())
            return;
        QString out;
        if (QFileInfo(file).fileName() != "cloud.json" ||
            !QFileInfo::exists(QFileInfo(file).dir().filePath("cloud.sha256"))) {
            out = QFileDialog::getSaveFileName(this, "选择新的点云索引目录");
            if (out.isEmpty())
                return;
        }
        read(file, out);
    });
}
CloudViewer::~CloudViewer() {
    if (job)
        job->cancel = true;
}
void CloudViewer::read(QString file, QString directory) {
    refresh(file, directory);
}
void CloudViewer::refresh(QString file, QString directory) {
    if (job)
        return;
    auto scan = file.isEmpty() ? scans->currentIndex() : 0;
    auto block = file.isEmpty() ? blocks->currentIndex() - 1 : -1;
    if (scan < 0)
        return;
    job = std::make_shared<Job>();
    open->setEnabled(false);
    scans->setEnabled(false);
    blocks->setEnabled(false);
    cancel->show();
    status->setText("正在校验并读取点云…");
    count->clear();
    view->assign({});
    auto watcher = new QFutureWatcher<Loaded>(this);
    connect(watcher, &QFutureWatcher<Loaded>::finished, this, [this, watcher, scan, block] {
        auto loaded = watcher->result();
        watcher->deleteLater();
        job.reset();
        open->setEnabled(true);
        cancel->hide();
        scans->setEnabled(true);
        blocks->setEnabled(true);
        if (!loaded.error.isEmpty()) {
            status->setText(loaded.error);
            return;
        }
        root = loaded.root;
        report = loaded.report;
        QSignalBlocker a(scans), b(blocks);
        scans->clear();
        for (auto &s : report->at("scans"))
            scans->addItem(QString::fromStdString(s.at("id").get<string>()));
        scans->setCurrentIndex(scan);
        blocks->clear();
        blocks->addItem("整帧分层预览");
        int n = 0;
        for (auto &part : report->at("scans")[scan].at("blocks"))
            blocks->addItem(QString("块 %1    /    %2 点").arg(++n).arg(part.at("count").get<int>()));
        blocks->setCurrentIndex(block + 1);
        view->assign(loaded.points);
        describe();
    });
    watcher->setFuture(
        QtConcurrent::run([token = job, doc = report, folder = root, file, directory, scan, block]() mutable {
            try {
                if (!file.isEmpty()) {
                    auto path = fs::u8path(file.toStdString());
                    if (directory.isEmpty()) {
                        folder = path.parent_path();
                        doc = std::make_shared<J>(openCloud(folder));
                    } else {
                        folder = fs::u8path(directory.toStdString());
                        auto suffix = QFileInfo(file).suffix().toLower();
                        J config;
                        if (suffix == "json")
                            config = J::parse(bytes(path));
                        else {
                            J s = {{"id", path.stem().u8string()},
                                   {"format", suffix == "pcd"   ? "pcd"
                                              : suffix == "csv" ? "table"
                                                                : "xyz"},
                                   {"path", path.filename().u8string()}};
                            config = {{"scans", J::array({s})}};
                        }
                        doc = std::make_shared<J>(indexCloud(config, path.parent_path(), folder, *token));
                    }
                }
                return Loaded{folder, doc, sample(folder, *doc, scan, block, *token), {}};
            } catch (const Cancelled &) {
                return Loaded{{}, {}, {}, "已取消读取"};
            } catch (const std::exception &e) {
                return Loaded{{}, {}, {}, QString::fromUtf8(e.what())};
            }
        }));
}
void CloudViewer::describe() {
    auto &s = report->at("scans").at(scans->currentIndex());
    count->setText(QString("有效 %1 点     /     无效 %2 点     /     显示 %3 点     /     逐点时间覆盖 %4 %")
                       .arg(s.at("valid").get<int>())
                       .arg(s.at("invalid").get<int>())
                       .arg(view->points->size())
                       .arg(num(s.at("time_fraction").get<double>() * 100)));
    QStringList issues;
    for (auto &r : s.at("blocked_by")) {
        static const std::map<string, QString> labels = {
            {"raw_state_unverified", "未确认原始扫描"},
            {"time_unknown", "时间定义未知"},
            {"duration_unknown", "缺扫描时长"},
            {"scan_stamp_unknown", "缺扫描时刻"},
            {"missing_point_time", "缺逐点时间"},
            {"time_outside_scan", "逐点时间越界"},
            {"point_order_or_wrap", "时间回绕或乱序"},
            {"constant_point_time", "无有效时间跨度"},
            {"implausible_time_span", "点时间跨度过短，请核对单位"},
            {"scan_clock_reversal", "扫描回跳"},
            {"scan_frequency_mismatch", "频率异常"},
            {"overlapping_or_reversed_scans", "扫描交叠或倒序"}};
        auto key = r.get<string>();
        issues << (labels.count(key) ? labels.at(key) : QString::fromStdString(key));
    }
    if (!report->at("dynamic_eligible").get<bool>() && issues.empty())
        issues << "其他扫描存在时间或状态异常";
    status->setText(issues.empty() ? "点时间检查通过，仍需核对时钟与传感器同步"
                                   : "仅静态查看    ·    " + issues.join("    /    "));
}
} // namespace studio
