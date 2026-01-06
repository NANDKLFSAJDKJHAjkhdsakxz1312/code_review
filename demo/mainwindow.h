#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <yaml-cpp/yaml.h>

#include <QMainWindow>
#include <cstdint>
#include <memory>

#include "controller/controller_api.h"


QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  MainWindow(QWidget *parent = nullptr);
  ~MainWindow();

 private:
  Ui::MainWindow *ui;
  std::unique_ptr<controller::ControllerInterface> robot_;

 private slots:
  void on_btn_s1_clicked();
  void on_btn_s2_clicked();
  void on_btn_s3_clicked();
  void on_btn_s4_clicked();

};
#endif  // MAINWINDOW_H

