#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QSlider>
#include <QLabel>
#include <cstdint>
#include <QTimer>
#include <memory>
#include <yaml-cpp/yaml.h>

#include "humanoidrobot.h"
#include "GlobalData.h"
#include "calculate.h"



QT_BEGIN_NAMESPACE
namespace Ui
{
    class MainWindow;
}
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

private slots:
    void on_chk_enable_status_stateChanged(int arg1);

    void on_chk_task_status_stateChanged(int arg1);

    void on_combo_trajectory_file_currentIndexChanged(int index);

    void on_speedFactorSlider_valueChanged(int value);

    void on_chk_processing_status_stateChanged(int arg1);
    
    void on_btn_return_to_zero_clicked();
    
private:
    Ui::MainWindow *ui;
    std::unique_ptr<HumanoidRobot> myRobot;      // 智能指针
    std::unique_ptr<CalculateClass> myCalculate; // 智能指针
    GlobalData &m_globalData;

    TaskInitParams *taskParams = nullptr; 

    // 存储滑条和标签对象指针的列表
    QList<QSlider*> jointSliders;
    QList<QLabel*> jointLabels;
    // 滑条更新相关函数
    QTimer *sliderUpdateTimer;  // 滑条更新定时器
    void init_sliders();
    void update_sliders_time();
    void on_slider_moved(int jointId, int value);



    // 状态表相关
    QTimer *statusUpdateTimer;
    void init_status_table();
    void update_status_table_time();
    void update_status_table_row(int jointIndex, const GlobalData::MidFreqData::JointDataDisplay& data);
    // 列索引定义
    QString cur_PDO_file_path;
    QString cur_motion_data_file_path;
    QString cur_joint_config_file_path;



    // 显示可选择的轨迹文件
    void populateTrajectoryFiles();
    void restartCalculationThread(const QString& filePath);

        enum StatusColumns
    {
        COL_JOINT_ID,
        COL_SLAVE_ID,
        COL_ERROR_CODE,
        COL_CONTROL_WORD,
        COL_STATUS_WORD,
        COL_MODE,
        COL_TARGET_POSITION,
        COL_ACTUAL_POSITION,
        COL_ACTUAL_VELOCITY,
        COL_TORQUE_ACTUAL,
        COL_ACTUAL_VEL_RAD,
        COL_ACTUAL_POS_RAD,
        // 根据需要添加更多列
        COL_COUNT  // 用于确定列数
    };

};
#endif // MAINWINDOW_H
