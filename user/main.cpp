
#include "zf_common_headfile.h"



//
//我在测试


// int main(int, char**) 
// {

//     while(1)
//     {
        
//         system_delay_ms(100);
//     }
// }


#include <opencv2/opencv.hpp>
using namespace cv;
int main() 
{
    // 参数0代表默认摄像头，在笔记本上指定灵眼需要使用参数1，在久久派上使用参数0
    VideoCapture cap(0);// 检查摄像头是否成功打开
if (!cap.isOpened()) 
{ 
    printf("错误：无法打开摄像头！请检查连接是否正确。\n"); 
    return -1;     
} 
// 设置视频编码格式为MJPEG 分辨率 320x240 帧率 120FPS    
cap.set(CAP_PROP_FOURCC, VideoWriter::fourcc('M', 'J', 'P', 'G')); cap.set(CAP_PROP_FRAME_WIDTH, 320); cap.set(CAP_PROP_FRAME_HEIGHT, 240); cap.set(CAP_PROP_FPS, 120);     
// 验证设置是否生效 
double actualWidth = cap.get(CAP_PROP_FRAME_WIDTH);  
double actualHeight = cap.get(CAP_PROP_FRAME_HEIGHT); 
double actualFps = cap.get(CAP_PROP_FPS); 
printf("摄像头配置信息：\n"); 
printf("分辨率：%.0fx%.0f\n", actualWidth, actualHeight); 
printf("帧率：%.0f FPS\n", actualFps); 
// 创建显示窗口   若久久派使用需注释掉 
//namedWindow("灵眼摄像头 - 实时画面", WINDOW_AUTOSIZE); Mat frame; 
while (true) 
{  
// 从摄像头读取一帧图像  
    cap >> frame;  
if (frame.empty())
{    
    printf("错误：获取到的图像为空！\n");    
    break;  
} 
 // 旋转图像180度 若正装请注释 
 //rotate(frame, frame, ROTATE_180);  
 // 显示图像 若久久派使用需注释掉 
 //imshow("灵眼摄像头 - 实时画面", frame); 
 // 1 ms 等待，按键 q 退出  若久久派使用需注释掉 
 //if (waitKey(1) == 'q') break; 
 } 
 // 释放摄像头资源cap.release();
// 关闭所有OpenCV窗口 若久久派使用需注释掉
//destroyAllWindows();return 0;
}    
