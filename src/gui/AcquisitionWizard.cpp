#include "AcquisitionWizard.hpp"
#include <QtConcurrent>
#include <cstring>
namespace studio {
AcquisitionWizard::AcquisitionWizard(QWidget *parent) : QWidget(parent) {
    auto stack = new QVBoxLayout(this);
    stack->setContentsMargins(0, 0, 0, 0);
    auto row = new QHBoxLayout;
    stack->addLayout(row);
    choose = new QPushButton("采集靶标…");
    row->addWidget(choose);
    layoutMode = new QComboBox;
    layoutMode->addItems({"Studio", "Kalibr AprilGrid"});
    row->addWidget(layoutMode);
    automatic = new QCheckBox("自动选帧");
    automatic->setChecked(true);
    automatic->setObjectName("captureAuto");
    row->addWidget(automatic);
    keep = new QPushButton("保留当前帧");
    keep->setObjectName("captureKeep");
    row->addWidget(keep);
    coverage = new QLabel;
    coverage->setFixedSize(103, 58);
    row->addWidget(coverage);
    state = new QLabel("未选择靶标，原始样本全部保留");
    state->setObjectName("coachState");
    state->setTextFormat(Qt::PlainText);
    state->setWordWrap(true);
    row->addWidget(state, 1);
    advice = new QLabel("动态采集请保留静止起止段，沿多个轴正反变速旋转。");
    advice->setWordWrap(true);
    advice->setTextFormat(Qt::PlainText);
    advice->setStyleSheet("background:#102b39;color:#8bdbd7;padding:6px");
    stack->addWidget(advice);
    connect(choose, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getOpenFileName(this, "选择 V2 靶标", {}, "JSON (*.json)");
        if (path.isEmpty())
            return;
        try {
            auto doc = J::parse(bytes(fs::u8path(path.toStdString())));
            auto parsed = Target::parse(doc);
            target = doc;
            state->setText("靶标  " + QString::fromStdString(parsed.id));
        } catch (const std::exception &e) {
            state->setText(QString::fromUtf8(e.what()));
        }
    });
    connect(automatic, &QCheckBox::toggled, this, [this](bool enabled) {
        if (running)
            command(enabled ? "auto\n" : "manual\n");
    });
    connect(keep, &QPushButton::clicked, this, [this] {
        if (recording && frames.contains(current)) {
            command("mark " + current.toUtf8() + " " + QByteArray::number(frames[current]) + "\n");
        }
    });
    active(false);
}
void AcquisitionWizard::configure(const J &cfg) {
    latest.clear();
    coverage->clear();
    auto options = cfg.value("coach", J::object());
    target = options.value("target", J(nullptr));
    layoutMode->setCurrentIndex(options.value("layout", "studio") == "kalibr");
    automatic->setChecked(options.value("automatic", true));
    state->setText(target.is_null() ? "未选择靶标，原始样本全部保留"
                                    : "靶标  " + QString::fromStdString(Target::parse(target).id));
}
void AcquisitionWizard::apply(J &cfg) const {
    auto &options = cfg["coach"];
    options["layout"] = layoutMode->currentIndex() ? "kalibr" : "studio";
    options["automatic"] = automatic->isChecked();
    if (!target.is_null())
        options["target"] = target;
}
void AcquisitionWizard::begin(J &cfg, bool save) {
    apply(cfg);
    latest.clear();
    guide = std::make_shared<capture::Coach>(cfg);
    frames.clear();
    segment.clear();
    coverage->clear();
    recording = save;
    state->setText("正在接收，预览统计按抽样计算");
}
void AcquisitionWizard::active(bool on) {
    running = on;
    choose->setEnabled(!on);
    layoutMode->setEnabled(!on);
    keep->setEnabled(on && recording && frames.contains(current));
}
void AcquisitionWizard::selected(QString id) {
    if (id != current) {
        current = id;
        coverage->clear();
        if (!latest.empty())
            display(latest);
    }
    active(running);
}
void AcquisitionWizard::observe(const J &m) {
    if (!guide)
        return;
    string event = m.at("event");
    if (event == "materializing") {
        recording = false;
        return;
    }
    if (event == "dataset") {
        guide.reset();
        display(m.at("report").at("coach"));
        return;
    }
    if (event == "mark") {
        state->setText(QString("已保留 %1 第 %2 帧")
                           .arg(QString::fromStdString(m.at("id").get<string>()))
                           .arg(m.at("sample").get<int>() + 1));
        return;
    }
    if (event == "resume") {
        for (auto &v : segment)
            ++v;
        return;
    }
    if (!m.contains("id"))
        return;
    string id = m.at("id");
    QString key = QString::fromStdString(id);
    if (event == "disconnect" || event == "drop" || event == "gap") {
        if (event == "disconnect")
            segment[key]++;
        if (!fitting)
            guide->gap(id);
        advice->setText(key + "  出现采样缺口，请检查连接和写入速度");
        return;
    }
    if (event != "sample")
        return;
    if (m.contains("thumbnail")) {
        frames[key] = m.at("count").get<int>() - 1;
        active(running);
    }
    if (fitting)
        return;
    if (m.contains("thumbnail")) {
        auto bytes = QByteArray::fromBase64(QByteArray::fromStdString(m.at("thumbnail").get<string>()));
        bool device = m.at("device_ns").is_number_integer() && m.at("device_ns") > 0;
        auto t =
            m.at("device_ns").is_number_integer() ? m.at("device_ns").get<Ns>() : m.at("host_ns").get<Ns>();
        auto g = guide;
        int ix = frames[key], seg = segment[key];
        bool select = automatic->isChecked();
        auto worker = new QFutureWatcher<J>(this);
        fitting = true;
        connect(worker, &QFutureWatcher<J>::finished, this, [this, worker, g] {
            auto result = worker->result();
            worker->deleteLater();
            fitting = false;
            if (g == guide && !result.empty())
                display(result);
        });
        worker->setFuture(QtConcurrent::run([bytes, g, id, ix, t, seg, select, device]() -> J {
            try {
                auto image = cv::imdecode(cv::Mat(1, int(bytes.size()), CV_8UC1, (void *)bytes.data()),
                                          cv::IMREAD_GRAYSCALE);
                g->image(id, ix, seg, t, image, select, device);
                return g->summary();
            } catch (...) {
                return {};
            }
        }));
    } else {
        if (m.contains("axes") && m.at("axes").is_array()) {
            auto &a = m.at("axes");
            guide->inertial(id, {a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()});
        }
        if (m.contains("xyz") && m.at("xyz").is_string()) {
            auto bytes = QByteArray::fromBase64(QByteArray::fromStdString(m.at("xyz").get<string>()));
            vector<V> points;
            for (int i = 0; i + 12 <= bytes.size(); i += 12) {
                float v[3];
                std::memcpy(v, bytes.constData() + i, 12);
                points.emplace_back(v[0], v[1], v[2]);
            }
            guide->geometry(id, points);
        }
        display(guide->summary());
    }
}
void AcquisitionWizard::display(const J &doc) {
    latest = doc;
    QStringList hints;
    for (auto &hint : doc.at("hints"))
        hints << QString::fromStdString(hint.get<string>());
    advice->setToolTip(hints.join("\n"));
    advice->setText(hints.isEmpty() ? "未触发补采提示，仍需独立复核。" : hints.mid(0, 3).join("    ·    "));
    auto &channels = doc.at("channels");
    auto id = current.toStdString();
    if (!channels.contains(id))
        return;
    auto &c = channels.at(id);
    QString description = guide ? "预览抽样" : "已生成数据集";
    if (c.contains("coverage_cells")) {
        QPixmap pm(102, 58);
        pm.fill(QColor("#091b28"));
        QPainter p(&pm);
        auto cells = c.at("coverage_cells").get<std::set<int>>();
        for (int i = 0; i < 48; i++)
            p.fillRect(3 + (i % 8) * 12, 2 + (i / 8) * 9, 10, 7,
                       cells.count(i) ? QColor("#64d9ba") : QColor("#21394d"));
        p.end();
        coverage->setPixmap(pm);
        description += QString("    覆盖 %1 / 48    姿态 %2    选中 %3")
                           .arg(cells.size())
                           .arg(c.at("distinct").get<int>())
                           .arg(doc.at("selected").at(id).size());
    } else if (c.contains("peak_rad_s"))
        description += QString("    峰值 %1 rad/s").arg(c.at("peak_rad_s").get<double>(), 0, 'f', 3);
    else
        description += QString("    法向特征值比 %1").arg(c.at("normal_ratio").get<double>(), 0, 'f', 3);
    state->setText(description);
}
} // namespace studio
