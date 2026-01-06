#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <yaml-cpp/yaml.h>

#include <QCheckBox>
#include <QCloseEvent>
#include <QLabel>
#include <QMainWindow>
#include <QSlider>
#include <QTimer>
#include <cstdint>
#include <memory>
#include <QString>

#include "communication/MotionCommunicator.h"
#include "controller/identifier.h"
#include "controller/zero_force_drag.h"
#include "controller/controller_impl.h"
#include "inc/GlobalData.h"
#include "inc/humanoidrobot.h"
#include "motionCapture/calculate.h"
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

 private slots:
  void on_chk_enable_status_stateChanged(int arg1);

  void on_chk_task_status_stateChanged(int arg1);

  void on_combo_trajectory_file_currentIndexChanged(int index);

  void on_speedFactorSlider_valueChanged(int value);

  void on_chk_processing_status_offline_stateChanged(int arg1);

  void on_chk_processing_status_online_stateChanged(int arg1);

  void on_chk_processing_status_online_sw_stateChanged(int arg1);

  void on_btn_return_to_zero_clicked();

  // 正弦波测试相关槽函数
  void on_checkBoxSineTest_stateChanged(int state);

  void on_sliderFreq_valueChanged(int value);

  void on_sliderAmp_valueChanged(int value);

  void on_btn_homing_method_clicked();

  void initLogger();

  void on_chk_StartTCP_stateChanged(int arg1);

  void on_comboBoxPoseChoose_currentIndexChanged(int index);

  void on_chk_StartUDP_stateChanged(int arg1);

  void on_checkBoxTorque_stateChanged(int state);

  // 统一处理 RadioButton 的点击
  void on_filter_type_toggled(bool checked);
  // 处理参数变化
  void on_filter_params_changed(double val);

 private:
  Ui::MainWindow *ui;
  std::unique_ptr<HumanoidRobot> myRobot;       // 智能指针
  std::unique_ptr<CalculateClass> m_calculate;  // 智能指针
  GlobalData &m_globalData;
  MotionCommunicator com_handler;
  // TaskInitParams *taskParams = nullptr;

  // TaskConfigManager *taskConfigManager = nullptr;
  void processStateChanged(QCheckBox *checkBox, void (CalculateClass::*startFunc)(), std::function<void()> onStart,
                           std::function<void()> onStop, const QString &modeName);

  // 存储滑条和标签对象指针的列表
  QList<QSlider *> jointSliders;
  QList<QLabel *> jointLabels;
  // 滑条更新相关函数
  QTimer *sliderUpdateTimer;  // 滑条更新定时器
  void init_sliders();
  void update_sliders_time();
  void on_slider_moved(int jointId, int value);

  // 状态表相关
  QTimer *statusUpdateTimer;
  void init_status_table();
  void update_status_table_time();
  void update_status_table_row(int jointIndex, const GlobalData::MidFreqData::JointDataDisplay &data);
  // 列索引定义
  QString cur_PDO_file_path;
  QString cur_motion_data_file_path;
  QString cur_joint_config_file_path;
  QString config_path;

  // 显示可选择的轨迹文件
  void populateTrajectoryFiles();
  void restartCalculationThread(const QString &filePath);
  void setLogLevel();

  enum StatusColumns {
    COL_JOINT_ID,
    COL_SLAVE_ID,
    COL_ERROR_CODE,
    COL_CONTROL_WORD,
    COL_STATUS_WORD,
    COL_MODE,
    COL_TARGET_POSITION,
    COL_ACTUAL_POSITION,
    COL_ACTUAL_DEG,
    COL_TARGET_VELOCITY,
    COL_ACTUAL_VELOCITY,
    COL_TARGET_TORQUE,
    COL_TORQUE_ACTUAL,
    COL_TORQUE_MOTOR,
    COL_BRAKE_CTRL,
    // 根据需要添加更多列
    COL_COUNT  // 用于确定列数
  };

  TaskInitParams loadTaskInitParamsFromYaml(const std::string &config_path);

 // *******************  Zhang Fan *****************************
 protected:
 void closeEvent(QCloseEvent *event) override;

 private:
  bool canClose();
  void init_ident();
  void updateIdStatus();
  void updateSliderTorque(int32_t joint, int value);
  void changeFcInputStatus(bool status);
  void changeGravityParamInputStauts(bool status);
  void updateControllerParam();
  bool checkCstStatus(int this_idx);
  bool loadFromYaml(const std::string &config_path)
  {
    try
    {
      YAML::Node config = YAML::LoadFile(config_path);

      bool is_self_encoder = config["is_self_encoder"].as<bool>(false);
      spdlog::info("is_self_encoder: {}", is_self_encoder);
      is_self_encoder_ = is_self_encoder;

      int spd_log_level = config["spd_log_level"].as<int>(2);
      spdlog::info("spd_log_level: {}", spd_log_level);
      spd_log_level_ = spd_log_level;
     
      return true;
    } catch (const YAML::Exception &e)
    {
      spdlog::error("YAML解析错误: {}", e.what());
      return false;
    } catch (const std::exception &e)
    {
      spdlog::error("加载设备时发生未知错误: {}", e.what());
      return false;
    }
  }

  std::unique_ptr<controller::Controller> controller_interface_;
  // std::unique_ptr<controller::ZeroForce> zero_force_controller; // TODO 统一替换为controller_interface后移除

  // QString config_path_;
  controller::ControllerData &controller_data_;
  int identify_joint_idx_ = 0;
  bool zero_is_set_       = false;
  bool zero_is_read_      = false;
  bool is_self_encoder_   = false;
  int spd_log_level_      = 2;

 private slots:
  void on_id_run_clicked();
  void on_id_update_clicked();
  void on_id_pos_save_clicked();
  void on_id_run_sin_clicked();
  void on_btn_saving_zero_clicked();

  void on_id_drag_en_stateChanged(int arg1);
  void on_id_gq_en_stateChanged(int arg1);
  void on_id_tauf_en_stateChanged(int arg1);
  void on_id_ic_en_stateChanged(int arg1);
  void on_id_cic_en_stateChanged(int arg1);

  void on_sliderTorque_valueChanged(int value);
  void on_sliderTorque_2_valueChanged(int value);
  void on_sliderTorque_3_valueChanged(int value);
  void on_sliderTorque_4_valueChanged(int value);
  void on_sliderTorque_5_valueChanged(int value);
  void on_sliderTorque_6_valueChanged(int value);
  void on_sliderTorque_7_valueChanged(int value);

  void on_radioButton_CSP_clicked();
  void on_radioButton_CSV_clicked();
  void on_radioButton_CST_clicked();
  void on_radioButton_Homing_clicked();
};
#endif  // MAINWINDOW_H

