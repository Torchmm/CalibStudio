#include "LagPlot.hpp"
#include "time/LagSearch.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString num(double x, int precision = 4) {
    return QString::number(x, 'g', precision);
}
struct Dot {
    double t;
    V visual, imu;
    bool hold;
};
struct Chart : QWidget {
    QVector<QPointF> curve;
    QVector<Dot> points;
    QVector<double> peaks;
    int axis = 0;
    QDoubleSpinBox *control = nullptr;
    QRectF sweep() const { return {76., 35., width() - 110., height() * .36}; }
    void setFromMouse(QMouseEvent *e) {
        if (curve.empty() || !sweep().contains(e->position()))
            return;
        auto a = sweep();
        control->setValue(curve.front().x() + (e->position().x() - a.left()) / a.width() *
                                                  (curve.back().x() - curve.front().x()));
    }
    void mousePressEvent(QMouseEvent *e) override { setFromMouse(e); }
    void mouseMoveEvent(QMouseEvent *e) override {
        if (e->buttons() & Qt::LeftButton)
            setFromMouse(e);
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#091521"));
        QColor text("#b5c5d6"), blue("#6daafc"), green("#57d8bf"), gold("#ffbd64");
        p.setPen(text);
        if (curve.empty()) {
            p.drawText(rect(), Qt::AlignCenter,
                       "导入同轴配对 CSV 或固定靶采集配置 JSON，也可复查已保存的 timecheck.json");
            return;
        }
        p.setRenderHint(QPainter::Antialiasing);
        auto a = sweep();
        auto grid = [&](QRectF area, double lo, double hi, double t0, double t1) {
            for (int i = 0; i <= 4; i++) {
                double f = i * .25, y = area.bottom() - area.height() * f, x = area.left() + area.width() * f;
                p.setPen(QColor("#233447"));
                p.drawLine(QPointF(area.left(), y), QPointF(area.right(), y));
                p.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()));
                p.setPen(text);
                p.drawText(QRectF(0, y - 11, area.left() - 10, 22), Qt::AlignRight | Qt::AlignVCenter,
                           num(lo + (hi - lo) * f));
                p.drawText(QRectF(x - 33, area.bottom() + 3, 66, 22), Qt::AlignCenter,
                           num(t0 + (t1 - t0) * f));
            }
        };
        double lo = 1, hi = -1, t0 = curve.front().x(), t1 = curve.back().x();
        for (auto pt : curve) {
            lo = std::min(lo, pt.y());
            hi = std::max(hi, pt.y());
        }
        double span = std::max(.0001, (hi - lo) * .06);
        lo -= span;
        hi += span;
        grid(a, lo, hi, t0, t1);
        auto x = [&](double v) { return a.left() + a.width() * (v - t0) / (t1 - t0); };
        p.drawText(16, 20, "训练相关系数     /     δ  (ms)       点击或拖动游标");
        p.setPen(gold);
        p.drawText(width() - 200, 20, "◆   候选峰");
        QPolygonF trace;
        for (auto pt : curve)
            trace << QPointF(x(pt.x()), a.bottom() - a.height() * (pt.y() - lo) / (hi - lo));
        p.setPen(QPen(green, 2));
        p.drawPolyline(trace);
        p.setPen(gold);
        for (double v : peaks)
            p.drawText(QRectF(x(v) - 9, a.top() - 12, 18, 20), Qt::AlignCenter, "◆");
        double cur = x(control->value());
        p.setPen(QPen(gold, 1.4, Qt::DashLine));
        p.drawLine(QPointF(cur, a.top()), QPointF(cur, a.bottom()));
        auto b = QRectF(a.left(), a.bottom() + 76, a.width(), height() - a.bottom() - 107);
        auto val = [&](V v) { return axis == 0 ? cv::norm(v) : v[axis - 1]; };
        double lim = .001;
        for (auto &pt : points)
            lim = std::max({lim, std::abs(val(pt.visual)), std::abs(val(pt.imu))});
        double end = points.back().t;
        double start = axis ? -lim : 0;
        auto px = [&](double t) { return b.left() + t / end * b.width(); };
        for (auto &pt : points)
            if (pt.hold) {
                p.fillRect(QRectF(px(pt.t), b.top(), b.right() - px(pt.t), b.height()), QColor("#27303b"));
                break;
            }
        grid(b, start, lim, 0, end);
        p.setPen(text);
        p.drawText(16, b.top() - 17, "首峰对齐   /   rad/s     ·     相对时间 (s)");
        p.drawText(width() - 190, b.top() - 17, "阴影为独立留出");
        for (int i = 0; i < 2; ++i) {
            p.setPen(QPen(i ? blue : green, 1.4));
            p.drawText(350 + i * 120, b.top() - 17, i ? "━   IMU" : "━   视觉");
            QPainterPath path;
            double last = -1;
            for (auto &pt : points) {
                QPointF q(px(pt.t),
                          b.bottom() - b.height() * (val(i ? pt.imu : pt.visual) - start) / (lim - start));
                if (last < 0 || pt.t - last > breakTime)
                    path.moveTo(q);
                else
                    path.lineTo(q);
                last = pt.t;
            }
            p.drawPath(path);
        }
    }
    double breakTime = .1;
};
struct Result {
    J data;
    QString error;
};
} // namespace
QByteArray LagPlot::example() {
    QByteArray out = "t_ms,gx,gy,gz,vx,vy,vz\n";
    const double scale[] = {1, .76, .15};
    for (int t = 0; t <= 2400; t += 5) {
        out += QByteArray::number(t);
        for (double u : {double(t), t + 12.})
            for (int k = 0; k < 3; k++) {
                double y = scale[k] * (std::sin(.023 * u + k) + .57 * std::sin(.039 * u + 2 * k) +
                                       .29 * std::cos(.066 * u + k));
                out += "," + QByteArray::number(y, 'f', 7);
            }
        out += '\n';
    }
    return out;
}
LagPlot::LagPlot(QWidget *parent, std::shared_ptr<const Channels> channels, int index) : QDialog(parent) {
    setWindowTitle("相机–IMU    /    时差诊断");
    resize(1110, 720);
    auto layout = new QVBoxLayout(this);
    layout->setSpacing(10);
    auto head = new QHBoxLayout;
    layout->addLayout(head);
    auto title = new QLabel("时差扫描    ·    t IMU = t 相机 + δ");
    title->setObjectName("brand");
    head->addWidget(title);
    head->addStretch();
    auto sample = new QPushButton("下载配对测试样例…");
    open = new QPushButton("打开 CSV / JSON…");
    save = new QPushButton("保存诊断…");
    stop = new QPushButton("取消");
    for (auto b : {sample, open, save, stop})
        head->addWidget(b);
    stop->hide();
    save->setEnabled(false);
    summary = new QLabel("同轴配对表仅用于检查时差。原图模式需固定靶、相机内参与采集时间。");
    summary->setWordWrap(true);
    summary->setStyleSheet("background:#143443;color:#94e4dc;padding:10px");
    layout->addWidget(summary);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    peaks = new QComboBox;
    peaks->setMinimumWidth(215);
    bar->addWidget(peaks);
    delta = new QDoubleSpinBox;
    delta->setObjectName("lagCursor");
    delta->setDecimals(1);
    delta->setSingleStep(.1);
    delta->setSuffix(" ms");
    bar->addWidget(delta);
    apply = new QPushButton("定位最优值");
    apply->setObjectName("bestLag");
    bar->addWidget(apply);
    cursor = new QLabel;
    bar->addWidget(cursor);
    bar->addStretch();
    axis = new QComboBox;
    axis->addItems({"角速度模长", "X 轴", "Y 轴", "Z 轴"});
    axis->setObjectName("lagAxis");
    bar->addWidget(axis);
    for (QWidget *w : QList<QWidget *>{axis, delta, apply, peaks})
        w->setEnabled(false);
    auto chart = new Chart;
    plot = chart;
    chart->control = delta;
    chart->setObjectName("lagChart");
    chart->setMinimumSize(760, 330);
    layout->addWidget(plot, 1);
    status = new QLabel("测试样例为已知延时的数学波形，仅供操作与算法回归。");
    status->setWordWrap(true);
    layout->addWidget(status);
    connect(sample, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "配对测试样例", "paired-test-12ms.csv", "CSV (*.csv)");
        if (path.isEmpty())
            return;
        QSaveFile file(path);
        auto csv = example();
        if (!file.open(QIODevice::WriteOnly) || file.write(csv) != csv.size() || !file.commit())
            status->setText(file.errorString());
        else
            status->setText("已导出测试样例  " + path);
    });
    connect(open, &QPushButton::clicked, this, [this] {
        auto f = QFileDialog::getOpenFileName(this, "同轴表、原图配置或已保存报告", {},
                                              "CSV / JSON (*.csv *.json)");
        if (!f.isEmpty())
            analyze(f);
    });
    connect(stop, &QPushButton::clicked, this, [this] {
        if (job)
            job->cancel = true;
    });
    connect(apply, &QPushButton::clicked, this, [this] {
        peaks->setCurrentIndex(0);
        delta->setValue(data.at("candidate_ms"));
    });
    connect(peaks, &QComboBox::currentIndexChanged, this, [this](int i) {
        if (i >= 0)
            delta->setValue(peaks->itemData(i).toDouble());
    });
    connect(axis, &QComboBox::currentIndexChanged, this, [chart](int i) {
        chart->axis = i;
        chart->update();
    });
    connect(delta, &QDoubleSpinBox::valueChanged, this, [this] { updateCursor(); });
    connect(save, &QPushButton::clicked, this, [this] {
        auto dest = QFileDialog::getSaveFileName(this, "选择新诊断目录", "lag-result");
        if (dest.isEmpty())
            return;
        try {
            Job token;
            saveLag(data, fs::u8path(dest.toStdString()), token);
            status->setText("已保存  " + dest);
        } catch (const std::exception &e) {
            status->setText(QString::fromUtf8(e.what()));
        }
    });
    if (channels && index >= 0)
        run({}, channels, index);
}
LagPlot::~LagPlot() {
    if (job)
        job->cancel = true;
}
void LagPlot::analyze(QString f) {
    run(f);
}
void LagPlot::run(QString file, std::shared_ptr<const Channels> c, int index) {
    if (job)
        return;
    job = std::make_shared<Job>();
    open->setEnabled(false);
    stop->show();
    save->setEnabled(false);
    status->setText("正在计算共同有效区间与留出误差…");
    auto watcher = new QFutureWatcher<Result>(this);
    connect(watcher, &QFutureWatcher<Result>::finished, this, [this, watcher] {
        auto r = watcher->result();
        watcher->deleteLater();
        job.reset();
        open->setEnabled(true);
        stop->hide();
        if (!r.error.isEmpty()) {
            status->setText(r.error);
            return;
        }
        try {
            display(std::move(r.data));
        } catch (const std::exception &e) {
            status->setText(QString::fromUtf8(e.what()));
        }
    });
    watcher->setFuture(QtConcurrent::run([file, c, index, token = job] {
        try {
            if (c)
                return Result{searchLag(c->streams.at(index), {}, J::object(), *token), {}};
            auto path = fs::u8path(file.toStdString());
            J config;
            if (file.endsWith(".csv", Qt::CaseInsensitive))
                config = {
                    {"channels", J::array({J{{"id", "paired"}, {"path", path.filename().u8string()}}})}};
            else {
                auto raw = bytes(path);
                config = J::parse(raw);
                if (config.value("task", "") == "timecheck") {
                    if (bytes(path.parent_path() / "timecheck.sha256") != digest(raw))
                        throw std::invalid_argument("诊断报告摘要不一致");
                    return Result{std::move(config), {}};
                }
            }
            return Result{timeCheck(config, path.parent_path(), *token), {}};
        } catch (const Cancelled &) {
            return Result{{}, "扫描已取消"};
        } catch (const std::exception &e) {
            return Result{{}, QString::fromUtf8(e.what())};
        }
    }));
}
void LagPlot::display(J doc) {
    QVector<QPointF> curve;
    QVector<Dot> series;
    QVector<double> gaps, values;
    for (auto &r : doc.at("curve"))
        curve.push_back({r.at("delta_ms").get<double>(), r.at("score").get<double>()});
    auto &rows = doc.at("series");
    Ns first = rows.at(0).at("time_ns");
    auto vec = [](const J &r) {
        return V(r.at(0).get<double>(), r.at(1).get<double>(), r.at(2).get<double>());
    };
    for (auto &r : rows) {
        double t = secondsSince(r.at("time_ns"), first);
        if (!series.empty())
            gaps << t - series.back().t;
        series.push_back({t, vec(r.at("visual")), vec(r.at("imu")), r.at("split") == "holdout"});
    }
    for (auto &r : doc.at("peaks"))
        values << r.at("delta_ms").get<double>();
    if (curve.size() < 2 || curve.back().x() <= curve.front().x() || series.size() < 2 ||
        series.back().t <= 0 || values.empty())
        throw std::invalid_argument("诊断报告缺少有效区间");
    std::sort(gaps.begin(), gaps.end());
    QStringList windows;
    for (auto &r : doc.at("windows"))
        windows << num(r.at("best_ms"));
    auto energy = vec(doc.at("axis_rms"));
    bool paired = doc.at("mode") == "paired_axes";
    bool unique = doc.at("unique");
    QString state =
        unique ? "单一候选峰" : "暂不确认  " + QString::fromStdString(doc.at("reason").get<string>());
    auto msg = QString("%1   ·   %2    %3 ms     |     训练 %4    留出 %5    有效跨度 %6 s    共同样本 %7\n"
                       "分窗峰值 %8 ms      近峰宽度 %9 ms      视觉 RMS  X %10   Y %11   Z %12 rad/s")
                   .arg(paired ? "同轴配对" : "固定靶模长")
                   .arg(state)
                   .arg(num(values.first()))
                   .arg(num(doc.at("fit").at("score"), 6))
                   .arg(num(doc.at("holdout").at("score"), 6))
                   .arg(num(series.last().t))
                   .arg(series.size())
                   .arg(windows.join("  /  "))
                   .arg(num(doc.at("near_peak_ms")))
                   .arg(num(energy[0]))
                   .arg(num(energy[1]))
                   .arg(num(energy[2]));
    auto foot =
        QString("留出 RMS    %1 rad/s    ·    相对零偏移 %2 rad/s    |    %3")
            .arg(num(doc.at("holdout").at("rms"), 6))
            .arg(doc.contains("holdout_rms_change") ? num(doc.at("holdout_rms_change")) : "范围外")
            .arg(paired ? "仅诊断时差，不估计空间外参" : "两个传感器坐标轴尚未对齐，分轴仅供检查激励");
    QStringList choices;
    for (auto &r : doc.at("peaks"))
        choices << QString("%1 ms    ·    ρ %2").arg(num(r.at("delta_ms")), num(r.at("score"), 6));
    data = std::move(doc);
    summary->setText(msg);
    status->setText(foot);
    auto chart = static_cast<Chart *>(plot);
    chart->curve = curve;
    chart->points = series;
    chart->breakTime = 1.55 * gaps[gaps.size() / 2];
    chart->peaks = values;
    delta->setRange(curve.front().x(), curve.back().x());
    peaks->clear();
    for (int i = 0; i < choices.size(); i++)
        peaks->addItem(choices[i], values[i]);
    apply->setEnabled(unique);
    for (QWidget *w : QList<QWidget *>{peaks, delta, axis, save})
        w->setEnabled(true);
    axis->setCurrentIndex(0);
    updateCursor();
}
void LagPlot::updateCursor() {
    if (data.empty())
        return;
    double v = delta->value();
    const auto &row = data.at("curve");
    auto i = std::clamp<int>(int(std::lround(v - row.front().at("delta_ms").get<double>())), 0,
                             int(row.size() - 1));
    const J *r = &row.at(i);
    for (auto &pk : data.at("peaks"))
        if (std::abs(pk.at("delta_ms").get<double>() - v) < 1.e-5)
            r = &pk;
    cursor->setText(QString("采样 %1 ms    ρ %2    RMS %3 rad/s")
                        .arg(num(r->at("delta_ms")), num(r->at("score"), 6), num(r->at("rms"))));
    plot->update();
}
} // namespace studio
