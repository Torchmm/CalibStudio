#include "ViReviewer.hpp"
#include "LagPlot.hpp"
#include "validation/ViChecks.hpp"
namespace studio {
namespace {
QString number(double x) {
    return QString::number(x, 'g', 5);
}
struct Trace : QWidget {
    const J *rows = nullptr;
    string key;
    int cursor = 0;
    bool visibleAxis[3] = {true, true, true};
    void mouseMoveEvent(QMouseEvent *e) override {
        if (!rows || rows->empty())
            return;
        double t = std::clamp((e->position().x() - 72.) / (width() - 110.), 0., 1.) *
                   rows->back().at("t").get<double>();
        auto it = std::lower_bound(rows->begin(), rows->end(), t,
                                   [](auto &r, double t) { return r.at("t").template get<double>() < t; });
        cursor = std::min(int(rows->size() - 1), int(it - rows->begin()));
        update();
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#091521"));
        p.setRenderHint(QPainter::Antialiasing);
        if (!rows || rows->empty() || !rows->at(0).contains(key))
            return;
        const QColor palette[] = {QColor("#57dbc4"), QColor("#ffba71"), QColor("#77adff")};
        double lo = 0., hi = 0.;
        for (auto &r : *rows)
            for (int i = 0; i < 3; ++i)
                if (visibleAxis[i]) {
                    double value = r.at(key).at(i);
                    lo = std::min(lo, value);
                    hi = std::max(hi, value);
                }
        double pad = std::max(1.e-8, (hi - lo) * .06);
        lo -= pad;
        hi += pad;
        QRectF area(72, 46, width() - 110, height() - 81);
        double last = std::max(1.e-8, rows->back().at("t").get<double>());
        auto x = [&](const J &r) { return area.left() + area.width() * r.at("t").get<double>() / last; };
        for (int i = 0; i <= 4; i++) {
            double u = i * .25, px = area.left() + u * area.width(), py = area.bottom() - u * area.height();
            p.setPen(QColor("#233447"));
            p.drawLine(QPointF(px, area.top()), QPointF(px, area.bottom()));
            p.drawLine(QPointF(area.left(), py), QPointF(area.right(), py));
            p.setPen(QColor("#a8bbcf"));
            p.drawText(QRectF(0, py - 10, 64, 20), Qt::AlignRight | Qt::AlignVCenter,
                       number(lo + (hi - lo) * u));
            p.drawText(QRectF(px - 35, area.bottom() + 5, 70, 20), Qt::AlignCenter, number(last * u) + " s");
        }
        auto &sel = rows->at(std::min(cursor, int(rows->size()) - 1));
        p.drawText(19, 23, "t   " + number(sel.at("t")) + " s");
        p.setPen(QPen(QColor("#a6bace"), 1, Qt::DashLine));
        p.drawLine(QPointF(x(sel), area.top()), QPointF(x(sel), area.bottom()));
        for (int i = 0; i < 3; i++)
            if (visibleAxis[i]) {
                QPolygonF line;
                for (auto &r : *rows)
                    line << QPointF(x(r), area.bottom() - area.height() *
                                                              (r.at(key).at(i).get<double>() - lo) /
                                                              (hi - lo));
                p.setPen(QPen(palette[i], 1.3));
                p.drawPolyline(line);
                p.drawText(190 + 180 * i, 23,
                           QString("━   %1   %2").arg(QString("XYZ").mid(i, 1), number(sel.at(key).at(i))));
            }
    }
};
} // namespace
ViReviewer::ViReviewer(QWidget *parent, const J &d) : QDialog(parent), a(d) {
    setWindowTitle("视惯复核    /    A 与 B");
    resize(1140, 710);
    auto layout = new QVBoxLayout(this);
    layout->setSpacing(10);
    auto top = new QHBoxLayout;
    layout->addLayout(top);
    auto title = new QLabel("独立复核");
    title->setObjectName("brand");
    top->addWidget(title);
    camera = new QComboBox;
    camera->setObjectName("viReviewCamera");
    auto views = vi::channelsForReview(a);
    for (auto &[id, row] : views.items())
        if (row.at("direct") == true && !row.at("holdout_rms_px").is_null())
            camera->addItem(QString::fromStdString(id));
    top->addWidget(camera);
    top->addStretch();
    auto lag = new QPushButton("参考时差扫描…");
    top->addWidget(lag);
    auto open = new QPushButton("载入 B 报告…");
    top->addWidget(open);
    snapshot = new QLabel;
    snapshot->setWordWrap(true);
    snapshot->setStyleSheet("background:#143443;color:#94e4dc;padding:11px");
    layout->addWidget(snapshot);
    auto options = new QHBoxLayout;
    layout->addLayout(options);
    segment = new QComboBox;
    segment->setObjectName("viReviewSegment");
    segment->addItems({"训练区间", "独立留出区间"});
    options->addWidget(segment);
    signal = new QComboBox;
    signal->setObjectName("viReviewSignal");
    signal->addItems(
        {"陀螺预测  rad/s", "加计预测  m/s²", "陀螺零偏  rad/s", "加计零偏  m/s²", "机体位置  m"});
    if (a.contains("raw_imu"))
        signal->addItems({"陀螺残差  rad/s", "加计残差  m/s²"});
    options->addWidget(signal);
    options->addStretch();
    auto trace = new Trace;
    plot = trace;
    trace->rows = &series;
    trace->setMouseTracking(true);
    trace->setMinimumHeight(220);
    for (int i = 0; i < 3; ++i) {
        auto axis = new QCheckBox(QString("XYZ").mid(i, 1));
        axis->setChecked(true);
        options->addWidget(axis);
        connect(axis, &QCheckBox::toggled, this, [trace, i](bool on) {
            trace->visibleAxis[i] = on;
            trace->update();
        });
    }
    layout->addWidget(plot, 1);
    delta = new QLabel("载入同机架另一次采集，比较方向、杆臂、时差和留出误差。");
    delta->setWordWrap(true);
    layout->addWidget(delta);
    layout->addWidget(new QLabel("手动试算    /    保持轨迹与评分点不变，仅在副本上扰动选中相机"));
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    for (int i = 0; i < 7; i++) {
        auto field = new QDoubleSpinBox;
        fields[i] = field;
        field->setObjectName("trial" + QString::number(i));
        field->setRange(i < 3 ? -10 : -50, i < 3 ? 10 : 50);
        field->setDecimals(3);
        field->setSingleStep(i < 3 ? .05 : i < 6 ? 1. : .1);
        field->setPrefix(i == 6 ? "δ  " : QString("XYZ").mid(i % 3, 1) + "  ");
        field->setSuffix(i < 3 ? " °" : i < 6 ? " mm" : " ms");
        bar->addWidget(field);
        connect(field, &QDoubleSpinBox::valueChanged, this, [this] { updateTrial(); });
    }
    auto reset = new QPushButton("复位");
    reset->setObjectName("viReset");
    bar->addWidget(reset);
    stats = new QLabel;
    stats->setWordWrap(true);
    stats->setStyleSheet("background:#192b3f;color:#ffc781;padding:10px");
    layout->addWidget(stats);
    connect(reset, &QPushButton::clicked, this, [this] {
        for (auto f : fields) {
            QSignalBlocker guard(f);
            f->setValue(0.);
        }
        updateTrial();
    });
    connect(open, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getOpenFileName(this, "选择第二次求解结果", {}, "结果 (vi.json)");
        if (path.isEmpty())
            return;
        try {
            compareWith(vi::readResult(fs::u8path(QFileInfo(path).absolutePath().toStdString())));
        } catch (const std::exception &e) {
            delta->setText(QString::fromUtf8(e.what()));
        }
    });
    connect(lag, &QPushButton::clicked, this, [this] {
        LagPlot view(this);
        view.display(a.at("seed").at("timing"));
        view.exec();
    });
    connect(camera, &QComboBox::currentIndexChanged, this, [this] { updateTrial(); });
    connect(segment, &QComboBox::currentIndexChanged, this, [this] { refreshPlot(); });
    connect(signal, &QComboBox::currentIndexChanged, this, [trace](int index) {
        const string keys[] = {"gyro", "accel", "bg", "ba", "p", "gyro_residual", "accel_residual"};
        trace->key = keys[index];
        trace->update();
    });
    trace->key = "gyro";
    refreshPlot();
    updateTrial();
}
void ViReviewer::refreshPlot() {
    series = vi::traces(a, segment->currentIndex() == 1);
    static_cast<Trace *>(plot)->cursor = 0;
    plot->update();
}
void ViReviewer::compareWith(const J &other) {
    b = other;
    updateTrial();
}
void ViReviewer::updateTrial() {
    try {
        auto id = camera->currentText().toStdString();
        auto row = vi::channelsForReview(a).at(id);
        auto &m = row.at("T_I_C");
        auto &g = a.at("gravity_world_m_s2");
        snapshot->setText(QString("A     /     重力 (m/s²)    %1    %2    %3         杆臂 (mm)    %4    %5   "
                                  " %6         时差 %7 ms")
                              .arg(number(g[0]), number(g[1]), number(g[2]),
                                   number(m[0][3].get<double>() * 1000), number(m[1][3].get<double>() * 1000),
                                   number(m[2][3].get<double>() * 1000), number(row.at("delta_ms"))));
        vi::Perturbation p;
        for (int i = 0; i < 3; i++) {
            p.degrees[i] = fields[i]->value();
            p.mm[i] = fields[i + 3]->value();
        }
        p.ms = fields[6]->value();
        current = vi::check(a, b, id, p);
        if (!b.empty()) {
            auto &rows = current.at("repeatability");
            delta->setText("B 未含选中相机");
            if (rows.contains(id)) {
                auto &r = rows.at(id);
                QString label = current.at("independent_recordings") == true ? "不同记录且时间不重叠"
                                                                             : "采集独立性未确认";
                auto n = [](const J &v) { return v.is_number() ? number(v) : QString("—"); };
                delta->setText(QString("A / B     %1    ·    方向差 %2°    杆臂差 %3 mm    时差 B − A  %4 ms "
                                       "   留出 %5 / %6 px")
                                   .arg(label, number(r.at("angle_deg")), number(r.at("lever_mm")),
                                        n(r.at("delta_ms")), n(r.at("holdout_a_px")),
                                        n(r.at("holdout_b_px"))));
            }
        }
        double rms = current.at("rms_px"), base = current.at("baseline_px");
        stats->setText(QString("%1    ·    %2 个独立评分点      原始 %3 px      复投 %4 px      变化 %5 px")
                           .arg(current.at("manual") == true ? "手动试算" : "原始快照")
                           .arg(current.at("points").get<int>())
                           .arg(number(base), number(rms), number(rms - base)));
    } catch (const std::exception &e) {
        current = J();
        stats->setText(QString::fromUtf8(e.what()));
    }
}
} // namespace studio
