#include "gui/MonoWorkspace.hpp"
#include <QtTest>
class Check : public QObject {
    Q_OBJECT
  private slots:
    void workspace() {
        Workspace w;
        w.resize(1366, 768);
        w.show();
        QTest::qWait(150);
        QVERIFY(!w.exportBtn->isEnabled());
        QVERIFY(w.request.frames.empty());
        auto snap = [&](QString n) {
            QApplication::processEvents();
            w.grab().save(n + ".png");
        };
        snap("empty");
        auto path = fs::absolute("../../data/wide");
        if (!fs::exists(path))
            QSKIP("BLOCKED_REAL_DATA");
        w.cols->setValue(8);
        w.import(path, {});
        w.cancelBtn->click();
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 60000);
        QVERIFY(w.set.runs.empty());
        w.import(path, {});
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 60000);
        QCOMPARE(int(w.request.frames.size()), 34);
        w.start(true);
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 120000);
        QVERIFY(w.exportBtn->isEnabled());
        snap("mono");
        w.model->setCurrentIndex(2);
        snap("DS");
        w.model->setCurrentIndex(3);
        snap("EUCM");
        QVERIFY(w.current()->ok());
        QTemporaryDir tmp;
        QVERIFY(tmp.isValid());
        auto out = tmp.path() + "/cli";
        QProcess cli;
        cli.start(QCoreApplication::applicationDirPath() + "/calib_cli",
                  {"mono", "--images", QString::fromStdString(path.u8string()), "--board", "8x6",
                   "--square-mm", "30", "--model", "eucm", "--output", out});
        QVERIFY(cli.waitForFinished(90000));
        QCOMPARE(cli.exitCode(), 0);
        auto d = J::parse(bytes(fs::u8path(out.toStdString()) / "eucm/result.json"));
        QVERIFY(d.at("parameters") == w.current()->seed.k.params());
        auto uncertainty = w.findChild<QPushButton *>("uncertainty");
        QVERIFY(uncertainty && uncertainty->isEnabled());
        QVERIFY(w.params->item(0, 2)->toolTip().contains("σ"));
        QVERIFY(d.at("quality").at("uncertainty") == w.current()->doc.at("quality").at("uncertainty"));
        QTimer::singleShot(120, []() {
            auto modal = QApplication::activeModalWidget();
            if (modal) {
                modal->grab().save("uncertainty.png");
                modal->close();
            }
        });
        uncertainty->click();
        QVERIFY(fs::exists("uncertainty.png"));
        auto roiTab = w.findChild<QWidget *>("regionTab");
        QVERIFY(roiTab);
        auto region = roiTab->findChild<QLabel *>("regionStats");
        auto clear = roiTab->findChild<QPushButton *>("clearRegion");
        QVERIFY(region && clear);
        QString originalParameters = QString::fromStdString(w.current()->seed.k.params().dump());
        w.tabs->setCurrentWidget(roiTab);
        w.canvas->fit();
        auto drag = [&] {
            auto end = w.canvas->mapFromScene(QPointF(240, 150));
            auto start = w.canvas->mapFromScene(QPointF(1040, 650));
            QTest::mousePress(w.canvas->viewport(), Qt::LeftButton, Qt::ShiftModifier, start);
            QTest::mouseMove(w.canvas->viewport(), end);
            QTest::mouseRelease(w.canvas->viewport(), Qt::LeftButton, Qt::ShiftModifier, end);
        };
        drag();
        auto regionData = [&]() { return projectData(w.request, w.set, path).value("measurement_roi", J()); };
        auto rect = regionData();
        QVERIFY(rect.is_array());
        QVERIFY(abs(rect[0].get<int>() - 240) < 8);
        QVERIFY(abs(rect[3].get<int>() - 500) < 12);
        QVERIFY(region->text().contains("未打开"));
        QVERIFY(w.exportBtn->isEnabled());
        QCOMPARE(QString::fromStdString(w.current()->seed.k.params().dump()), originalParameters);
        snap("measurement");
        clear->click();
        QVERIFY(regionData().is_null());
        w.view->setCurrentIndex(3);
        drag();
        QVERIFY(regionData().is_null());
        w.view->setCurrentIndex(2);
        drag();
        w.tabs->setCurrentIndex(0);
        w.advanced->setChecked(true);
        QCOMPARE(w.manualCamera().at("source").get<string>(), string("manual"));
        w.advanced->setChecked(false);
        QVERIFY(w.bars->ids.size() > 2);
        QTest::mouseClick(w.bars, Qt::LeftButton, {}, QPoint(4, 10));
        QCOMPARE(w.selected, w.bars->ids.front());
        w.tabs->setCurrentIndex(2);
        snap("comparison");
        QTimer::singleShot(150, []() {
            auto modal = QApplication::activeModalWidget();
            if (modal) {
                modal->grab().save("quality.png");
                modal->close();
            }
        });
        w.checks();
        QVERIFY(fs::exists("quality.png"));
        w.tabs->setCurrentIndex(0);
        w.aux->setCurrentIndex(1);
        w.worst();
        snap("worst");
        QTimer::singleShot(120, []() {
            auto d = QApplication::activeModalWidget();
            if (d) {
                d->grab().save("export.png");
                d->close();
            }
        });
        w.exportDialog();
        auto file = fs::path("ui-project-" + std::to_string(cv::getTickCount()) + ".json");
        w.save(file);
        w.open(file);
        fs::remove(file);
        QVERIFY(regionData() == rect);
        QVERIFY(w.exportBtn->isEnabled());
        w.reference = w.request;
        w.A = w.set;
        w.start(false, true);
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 60000);
        QVERIFY(!w.finalBtn->isEnabled());
        QVERIFY(!region->text().contains("未打开"));
        auto versions = w.findChild<QPushButton *>("versions");
        QVERIFY(versions && versions->isEnabled());
        auto archive = fs::u8path(tmp.path().toStdString()) / "history.json";
        w.save(archive);
        auto project = J::parse(bytes(archive));
        QCOMPARE(int(project.at("history").size()), 2);
        w.open(archive);
        auto bad = fs::u8path(tmp.path().toStdString()) / "broken.json";
        project["history"][0]["runs"]["eucm"]["doc"]["parameters"]["fx"] = 42;
        writeFile(bad, project.dump());
        QVERIFY_EXCEPTION_THROWN(w.open(bad), std::exception);
        QVERIFY(!w.finalBtn->isEnabled());
        bool chosen = false;
        QTimer::singleShot(120, [&] {
            auto modal = QApplication::activeModalWidget();
            if (!modal)
                return;
            modal->grab().save("versions.png");
            auto table = modal->findChild<QTableWidget *>("versionTable");
            auto restore = modal->findChild<QPushButton *>("restoreVersion");
            if (table && restore) {
                for (int i = 0; i < table->rowCount(); i++) {
                    if (table->item(i, 0)->text() == "1" && table->item(i, 1)->text() == "double_sphere") {
                        table->selectRow(i);
                        chosen = restore->isEnabled();
                        if (chosen) {
                            restore->click();
                            return;
                        }
                    }
                }
            }
            modal->close();
        });
        versions->click();
        QVERIFY(chosen);
        QCOMPARE(w.id(), string("double_sphere"));
        QVERIFY(w.valid() && w.set.finalModel.empty());
        QVERIFY(!w.finalBtn->isEnabled());
        w.import(path, {});
        w.cancelBtn->click();
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 60000);
        QVERIFY(versions->isEnabled());
        QVERIFY(!w.A.runs.empty());
        for (auto b : w.findChildren<QPushButton *>())
            if (b->text() == "回滚 A")
                b->click();
        QVERIFY(!w.finalBtn->isEnabled());
        w.cols->setValue(9);
        QVERIFY(!w.exportBtn->isEnabled());
        QVERIFY(!uncertainty->isEnabled());
        w.resize(1920, 1080);
        snap("large");
    }
};
QTEST_MAIN(Check)
#include "T10_Workspace.moc"
