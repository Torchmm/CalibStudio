#include "LiWorkspace.hpp"
#include "li/LiSolver.hpp"
#include "validation/LiChecks.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString num(const J &x, double scale = 1) {
    return x.is_number() ? QString::number(x.get<double>() * scale, 'f', 3) : QString("—");
}
QString text(const J &x) {
    return QString::fromStdString(x.get<string>());
}
struct Response {
    J doc;
    QString error;
};
} // namespace
class LiWorkspace::Plot final : public QWidget {
    LiWorkspace *ui;
    bool isCloud;
    QPoint anchor;
    double yaw = -.4, pitch = .84, zoom = 1;

  public:
    Plot(LiWorkspace *w, bool points) : ui(w), isCloud(points) { setMinimumSize(410, isCloud ? 245 : 155); }
    void mousePressEvent(QMouseEvent *e) override {
        anchor = e->pos();
        if (!isCloud && ui->slider->isEnabled() && ui->channel->currentIndex() < 4)
            ui->slider->setValue(
                qRound(double(e->pos().x() - 30) * ui->slider->maximum() / std::max(1, width() - 60)));
    }
    void mouseMoveEvent(QMouseEvent *e) override {
        if (isCloud) {
            yaw += .01 * (e->pos() - anchor).x();
            pitch += .01 * (e->pos() - anchor).y();
            anchor = e->pos();
            update();
        }
    }
    void wheelEvent(QWheelEvent *e) override {
        zoom = std::clamp(zoom * std::pow(1.001, e->angleDelta().y()), .1, 50.);
        update();
    }
    void mouseDoubleClickEvent(QMouseEvent *) override {
        yaw = -.4;
        pitch = .84;
        zoom = 1;
        update();
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#0b1825"));
        p.setRenderHint(QPainter::Antialiasing);
        if (ui->doc.empty())
            return;
        try {
            auto &doc = ui->doc;
            auto &r = doc.at("review");
            auto &frames = r.at("frames");
            int n = ui->slider->value();
            auto &frame = frames.at(n);
            auto green = QColor("#59dfc8"), gold = QColor("#ffbf64"), blue = QColor("#78a9ff");
            if (isCloud) {
                for (int view = 0; view < 2; view++) {
                    QRect box(view * width() / 2, 0, width() / 2, height());
                    p.save();
                    p.setClipRect(box);
                    p.setPen(QColor("#254257"));
                    p.drawRect(box.adjusted(0, 0, -1, -1));
                    p.drawLine(box.left(), box.center().y(), box.right(), box.center().y());
                    p.drawLine(box.center().x(), 0, box.center().x(), box.bottom());
                    double scale = zoom * std::min(box.width(), height()) / 10.;
                    for (auto &row : frame.at("points")) {
                        auto &v = row[3 + view];
                        double x = v[0], y = v[1], z = v[2];
                        auto a = x * cos(yaw) - y * sin(yaw),
                             b = (x * sin(yaw) + y * cos(yaw)) * sin(pitch) + z * cos(pitch);
                        auto pos = QPointF(box.center()) + scale * QPointF(a, -b);
                        QColor ink = view ? green : gold;
                        int mode = ui->color->currentIndex();
                        if (mode == 1)
                            ink = QColor::fromHsvF(std::clamp(.4 + row[1].get<double>() * 9e-9, .01, .8), .67,
                                                   .95);
                        if (mode == 2)
                            ink = row[2].is_number()
                                      ? QColor::fromHsv((row[2].get<int>() * 47) % 360, 180, 235)
                                      : QColor("#8799a7");
                        p.setPen(QPen(ink, 3.5, Qt::SolidLine, Qt::RoundCap));
                        p.drawPoint(pos);
                    }
                    p.setPen(view ? green : gold);
                    p.drawText(box.left() + 16, 23,
                               view ? "逐点补偿    /    参考时刻" : "原始扫描    /    传感器系");
                    p.restore();
                }
                return;
            }
            int mode = ui->channel->currentIndex();
            vector<QPointF> data[3];
            double low = 1e100, high = -1e100;
            auto add = [&](int axis, double x, double y) {
                data[axis].push_back({x, y});
                low = std::min(low, y);
                high = std::max(high, y);
            };
            double cursor = double(n) / std::max(1., double(frames.size() - 1));
            if (mode < 2) {
                auto &imu = r.at("imu");
                auto t0 = imu.front()[0].get<Ns>(), t1 = imu.back()[0].get<Ns>();
                double duration = double(t1 - t0);
                for (auto &v : imu)
                    for (int j = 0; j < 3; j++)
                        add(j, (v[0].get<Ns>() - t0) / duration, v[mode + 1][j]);
                cursor = (frame.at("stamp_ns").get<Ns>() - t0 + doc.at("delta_ms").get<double>() * 1.e6) /
                         duration;
            } else if (mode == 2) {
                auto &s = doc.at("trajectory");
                auto &nodes = s.at("knots");
                for (int i = 0; i < int(nodes.size()); i++)
                    for (int j = 0; j < 3; j++)
                        add(j, double(i) / (nodes.size() - 1), nodes[i].at("p")[j]);
                cursor = (frame.at("stamp_ns").get<Ns>() - s.at("start_ns").get<Ns>() +
                          doc.at("delta_ms").get<double>() * 1e6) /
                             s.at("step_ns").get<double>() / (nodes.size() - 1) +
                         1. / (nodes.size() - 1);
            } else if (mode == 3) {
                for (int i = 0; i < int(frames.size()); i++) {
                    auto &v = frames[i].at("plane");
                    if (!v.at("after_rms_m").is_number())
                        continue;
                    double x = double(i) / (frames.size() - 1);
                    add(0, x, 1000 * v.at("before_rms_m").get<double>());
                    add(1, x, 1000 * v.at("after_rms_m").get<double>());
                }
            } else {
                auto &curve = doc.at("initializer").at("timing").at("curve");
                double a = curve.front().at("delta_ms"), b = curve.back().at("delta_ms");
                cursor = (doc.at("delta_ms").get<double>() - a) / (b - a);
                for (auto &v : curve)
                    add(1, (v.at("delta_ms").get<double>() - a) / (b - a), v.at("score"));
            }
            if (low > high)
                return;
            QRectF bounds(30, 31, width() - 60, height() - 48);
            p.setPen(QColor("#254257"));
            for (int j = 0; j <= 4; j++) {
                double y = bounds.top() + bounds.height() * j / 4;
                p.drawLine(QPointF(bounds.left(), y), QPointF(bounds.right(), y));
            }
            QColor inks[]{gold, green, blue};
            for (int j = 0; j < 3; j++) {
                QPolygonF path;
                for (auto &pt : data[j])
                    path << QPointF(bounds.left() + bounds.width() * pt.x(),
                                    bounds.bottom() -
                                        bounds.height() * (pt.y() - low) / std::max(1e-8, high - low));
                p.setPen(QPen(inks[j], 1.4));
                p.drawPolyline(path);
            }
            p.setPen(QColor("#f1f4ff"));
            double x = bounds.left() + cursor * bounds.width();
            p.drawLine(QPointF(x, bounds.top()), QPointF(x, bounds.bottom()));
            p.drawText(30, 20,
                       QString("%1    [%2, %3]")
                           .arg(ui->channel->currentText())
                           .arg(low, 0, 'f', 3)
                           .arg(high, 0, 'f', 3));
            p.drawText(width() - 250, 20,
                       mode < 3    ? "橙 X     绿 Y     蓝 Z"
                       : mode == 3 ? "橙 原始     绿 补偿"
                                   : "白线   联合时差");
        } catch (const std::exception &) {
            p.drawText(25, 30, "无法读取曲线");
        }
    }
};
LiWorkspace::LiWorkspace(QWidget *parent) : QDialog(parent) {
    resize(1150, 820);
    setWindowTitle("雷达与 IMU    /    时空联合标定");
    auto layout = new QVBoxLayout(this);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("雷达惯性标定");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    load = new QPushButton("打开配置 / 结果…");
    solve = new QPushButton("联合求解…");
    cancel = new QPushButton("取消");
    other = new QPushButton("跨次复核…");
    for (auto b : {load, solve, cancel, other})
        bar->addWidget(b);
    summary = new QLabel("选择带逐点时间的原始扫描索引和六轴 IMU 配置。");
    summary->setWordWrap(true);
    summary->setStyleSheet("background:#143443;color:#94e4dc;padding:11px");
    layout->addWidget(summary);
    auto controls = new QHBoxLayout;
    layout->addLayout(controls);
    controls->addWidget(new QLabel("同步视角    ·    拖动旋转，滚轮缩放，双击复位"));
    controls->addStretch();
    color = new QComboBox;
    color->setObjectName("liColor");
    color->addItems({"补偿状态", "点时", "线号"});
    controls->addWidget(color);
    direction = new QComboBox;
    direction->addItems({"雷达 → IMU   T_I_L", "IMU → 雷达   T_L_I"});
    controls->addWidget(direction);
    cloud = new Plot(this, true);
    layout->addWidget(cloud, 4);
    slider = new QSlider(Qt::Horizontal);
    slider->setObjectName("liScan");
    layout->addWidget(slider);
    detail = new QLabel;
    detail->setWordWrap(true);
    detail->setMinimumHeight(48);
    detail->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(detail);
    channel = new QComboBox;
    channel->setObjectName("liSignal");
    channel->addItems(
        {"陀螺   rad/s", "比力   m/s²", "轨迹控制点   m", "点面 RMS   mm", "时差相关系数   /   δL (ms)"});
    layout->addWidget(channel);
    trace = new Plot(this, false);
    layout->addWidget(trace, 2);
    status = new QLabel("未估时差和不可观方向不作为标定结果。");
    status->setObjectName("liStatus");
    status->setWordWrap(true);
    layout->addWidget(status);
    connect(slider, &QSlider::valueChanged, this, [this] { inspect(); });
    for (auto box : {channel, color, direction})
        connect(box, &QComboBox::currentIndexChanged, this, [this] { inspect(); });
    connect(load, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getOpenFileName(this, "打开求解配置或 li.json", {}, "JSON (*.json)");
        if (!path.isEmpty())
            open(path);
    });
    connect(other, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getExistingDirectory(this, "第二次独立求解目录");
        if (!path.isEmpty())
            compare(path);
    });
    connect(solve, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "新结果目录", "li-run");
        if (!path.isEmpty())
            solveTo(path);
    });
    connect(cancel, &QPushButton::clicked, this, [this] {
        if (token)
            token->cancel = true;
    });
    refresh();
}
LiWorkspace::~LiWorkspace() {
    if (token)
        token->cancel = true;
}
void LiWorkspace::refresh() {
    load->setEnabled(!token);
    solve->setEnabled(!token && !cfg.empty());
    cancel->setVisible(bool(token));
    slider->setEnabled(!token && !doc.empty());
    for (auto box : {direction, color, channel})
        box->setEnabled(slider->isEnabled());
    other->setEnabled(slider->isEnabled());
}
void LiWorkspace::open(QString path) {
    if (token)
        return;
    try {
        auto p = fs::u8path(path.toStdString());
        auto d = J::parse(bytes(p));
        if (d.value("task", "") == "li_solve") {
            auto result = li::read(p.parent_path());
            li::checks(result);
            doc = std::move(result);
            cfg = J();
            display();
        } else {
            if (!d.contains("cloud") || !d.contains("channels"))
                throw std::invalid_argument("需要点云与惯性配置或联合结果");
            doc = J();
            detail->clear();
            cloud->update();
            trace->update();
            cfg = std::move(d);
            base = p.parent_path();
            summary->setText(QString("待求解    ·    已预留 %1 帧    ·    只使用原始点时")
                                 .arg(cfg.value("holdout_ids", J::array()).size()));
            status->setText(path);
        }
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
    }
    refresh();
}
void LiWorkspace::solveTo(QString path) {
    if (token || cfg.empty())
        return;
    token = std::make_shared<Job>();
    refresh();
    status->setText("配准、惯性对齐及逐点优化中…");
    auto w = new QFutureWatcher<Response>(this);
    connect(w, &QFutureWatcher<Response>::finished, this, [this, w] {
        auto r = w->result();
        w->deleteLater();
        token.reset();
        if (r.error.isEmpty()) {
            doc = std::move(r.doc);
            display();
        } else
            status->setText(r.error);
        refresh();
    });
    w->setFuture(
        QtConcurrent::run([src = base, input = cfg, job = token, dest = fs::u8path(path.toStdString())] {
            try {
                auto init = li::seed(input, src, *job);
                if (!init.at("usable").get<bool>()) {
                    li::publish(init, dest, *job);
                    return Response{{}, "初值不可用，已保存诊断    " + text(init.at("reason"))};
                }
                auto r = li::solve(init, src, *job);
                r["initializer"] = std::move(init);
                li::publish(r, dest, *job);
                return Response{li::read(dest), {}};
            } catch (const Cancelled &) {
                return Response{{}, "已取消"};
            } catch (const std::exception &e) {
                return Response{{}, QString::fromUtf8(e.what())};
            }
        }));
}
void LiWorkspace::display() {
    auto &s = doc.at("holdout");
    summary->setText(
        QString("参与 %1 帧    ·    留出 %2 帧    |    留出点面 RMS   %3 → %4 mm    |    δL   %5 ms    ·    "
                "t IMU = t 雷达 + δL")
            .arg(doc.at("training_ids").size())
            .arg(doc.at("holdout_ids").size())
            .arg(num(s.at("before_rms_m"), 1000), num(s.at("after_rms_m"), 1000), num(doc.at("delta_ms"))));
    slider->setRange(0, int(doc.at("review").at("frames").size()) - 1);
    slider->setValue(slider->maximum() / 2);
    auto last = doc.at("iterations").back();
    status->setText(
        QString("%1   ·   %2    ·    固定对应条件秩 %3 / %4    ·    %5    ·    未独立验收")
            .arg(doc.at("usable") == true ? "求解完成" : "弱约束或触边",
                 last.at("status") == "iteration_limit" ? "达到迭代上限" : text(last.at("status")))
            .arg(doc.at("information").at("rank").get<int>())
            .arg(doc.at("information").at("dimension").get<int>())
            .arg(doc.at("fixed_delta") == true ? "固定时差" : "估计时差"));
    inspect();
}
void LiWorkspace::inspect() {
    if (doc.empty())
        return;
    auto &f = doc.at("review").at("frames").at(slider->value());
    auto &m = doc.at(direction->currentIndex() ? "T_L_I" : "T_I_L");
    QStringList rows;
    for (int i = 0; i < 3; i++)
        rows << QString("[%1   %2   %3]").arg(num(m[i][0]), num(m[i][1]), num(m[i][2]));
    bool ring = false;
    for (auto &p : f.at("points"))
        if (!p[2].is_null())
            ring = true;
    detail->setText(QString("%1    ·    %2    ·    %3 / %4 点    ·    %5    ·    本帧 RMS    %6 → %7 mm\nR   "
                            " %8     t (mm)    [%9   %10   %11]")
                        .arg(text(f.at("id")), f.at("held") == true ? "留出" : "参与求解")
                        .arg(f.at("points").size())
                        .arg(f.at("count").get<int>())
                        .arg(ring ? "有线号" : "未提供线号", num(f.at("plane").at("before_rms_m"), 1000),
                             num(f.at("plane").at("after_rms_m"), 1000), rows.join(" "), num(m[0][3], 1000),
                             num(m[1][3], 1000), num(m[2][3], 1000)));
    cloud->update();
    trace->update();
}
void LiWorkspace::compare(QString dir) {
    if (doc.empty() || token)
        return;
    try {
        auto check = li::checks(doc, li::read(fs::u8path(dir.toStdString())));
        auto &diff = check.at("repeat");
        status->setText(
            QString(
                "两次结果差    ·    角度 %1°    ·    平移 %2 mm    ·    时差 %3 ms    ·    采集独立性需核验")
                .arg(num(diff.at("angle_deg")), num(diff.at("lever_mm")),
                     num(diff.at("delta_difference_ms"))));
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
    }
}
} // namespace studio
