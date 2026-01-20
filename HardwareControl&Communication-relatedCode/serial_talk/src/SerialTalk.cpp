#include <ros/ros.h>
#include <std_msgs/String.h>
#include <serial/serial.h>
#include "plumbing_pub/car_control.h"
#include <time.h>
using namespace std;

// 协议相关定义
#define FRAME_LENTH               16    // 协议帧长度
#define FRAME_START               0xAA  // 协议帧帧头
#define FRAME_END                 '/'   // 协议帧帧尾
#define FRAME_CHECK_BEGIN          1    // 校验开始位 RxBuf[1]
#define FRAME_CHECK_SUM            14    // 校验和位 RxBuf[14]
#define FRAME_CHECK_NUM           13    // 需要校验的字节数
#define FILL_VALUE                0x55  // 填充值
//------------------- 写入指令码----------------------------------------------------------------------
#define CODE_CONTROL_RESET        0x01   //初始化指令码标志位
#define CODE_CONTROL_Y_MOV       0x02   //y轴运动标志位
#define CODE_CONTROL_Y_POSITION        0x03   //y轴位置指令码标志位
#define CODE_CONTROL_Z_POSITION        0x04   //z轴运动指令码标志位
#define CODE_CONTROL_X_POSITION        0x05   //X轴运动指令码标志位
// --------------------------------------------------------------------------------------------------------


unsigned char TxBuf[FRAME_LENTH];
unsigned char RxBuf[FRAME_LENTH];

int flag =0;

typedef union {
  uint8_t    Byte[4];
  float   Float;
}Format_UnionTypedef;

typedef struct {
  uint8_t Code ;  	
  Format_UnionTypedef data[3];//数据帧有3个参数
}MSG_TypeDef;

MSG_TypeDef MyMsg;

serial::Serial ser;

void callback(const plumbing_pub::car_control::ConstPtr &cmd)
{
	for (int i = 0; i < FRAME_LENTH; i++)
	{
	  TxBuf[i] = FILL_VALUE; // 帧字节填充 0x55

    }

	flag= (int)cmd->instruction_code_flag;
	// printf("标志位=%x",flag);
	switch (flag )
	{

	// 系统初始化，对应指令码0x01，发送初始化标志位int_flag=1
	case 1:
		MyMsg.data[0].Float = (float)cmd->int_flag;
		// cout << "int_flag = " << (float)cmd->int_flag << endl;
		// printf("系统初始化" );
		TxBuf[0] = FRAME_START;			  // ֡填充帧头
		TxBuf[1] = CODE_CONTROL_RESET;    // 填充指令码：初始化

		TxBuf[2] = MyMsg.data[0].Byte[0];
		TxBuf[3] = MyMsg.data[0].Byte[1];
		TxBuf[4] = MyMsg.data[0].Byte[2];
		TxBuf[5] = MyMsg.data[0].Byte[3];
		
		TxBuf[FRAME_CHECK_SUM] = 0x00;
		TxBuf[FRAME_LENTH-1] = FRAME_END;   // ֡填充帧尾
		// for(int i = 0; i < 16;i++)
		// {
		// 	printf("%x ", TxBuf[i]);
		// }
		// printf("\r\n");

		ser.write(TxBuf, FRAME_LENTH);
		break;
	// 启动Y轴，y_move仅仅作为启动标志位
	case 2:
		MyMsg.data[0].Float = (float)cmd->y_move;

		TxBuf[0] = FRAME_START;			  // ֡填充帧头
		TxBuf[1] = CODE_CONTROL_Y_MOV;    // 填充指令码：y轴启动

		TxBuf[2] = MyMsg.data[0].Byte[0];
		TxBuf[3] = MyMsg.data[0].Byte[1];
		TxBuf[4] = MyMsg.data[0].Byte[2];
		TxBuf[5] = MyMsg.data[0].Byte[3];
		
		TxBuf[FRAME_CHECK_SUM] = 0x00;
		TxBuf[FRAME_LENTH-1] = FRAME_END;   // ֡填充帧尾
		// for(int i = 0; i < 16;i++)
		// {
		// 	printf("%x ", TxBuf[i]);
		// }
		// printf("\r\n");

		ser.write(TxBuf, FRAME_LENTH);
		break;

	// 发送Y轴转动指令
	case 3:
		MyMsg.data[0].Float = (float)cmd->y_position;
		TxBuf[0] = FRAME_START;			  // ֡填充帧头
		TxBuf[1] = CODE_CONTROL_Y_POSITION;    // 填充指令码：向y轴发送值
		TxBuf[2] = MyMsg.data[0].Byte[0];
		TxBuf[3] = MyMsg.data[0].Byte[1];
		TxBuf[4] = MyMsg.data[0].Byte[2];
		TxBuf[5] = MyMsg.data[0].Byte[3];
		TxBuf[FRAME_CHECK_SUM] = 0x00;
		TxBuf[FRAME_LENTH-1] = FRAME_END;   // ֡填充帧尾
		// for(int i = 0; i < 16;i++)
		// {
		// 	printf("%x ", TxBuf[i]);
		// }
		// printf("\r\n");

		ser.write(TxBuf, FRAME_LENTH);
		break;

	// 发送Z轴转动指令
	case 4:
		MyMsg.data[0].Float = (float)cmd->z_position;
		TxBuf[0] = FRAME_START;			  // ֡填充帧头
		TxBuf[1] = CODE_CONTROL_Z_POSITION;    // 填充指令码：z轴运动
		TxBuf[2] = MyMsg.data[0].Byte[0];
		TxBuf[3] = MyMsg.data[0].Byte[1];
		TxBuf[4] = MyMsg.data[0].Byte[2];
		TxBuf[5] = MyMsg.data[0].Byte[3];
		TxBuf[FRAME_CHECK_SUM] = 0x00;
		TxBuf[FRAME_LENTH-1] = FRAME_END;   // ֡填充帧尾
		// for(int i = 0; i < 16;i++)
		// {
		// 	printf("%x ", TxBuf[i]);
		// }
		// printf("\r\n");

		ser.write(TxBuf, FRAME_LENTH);
		break;

		// 发送X轴运动指令
		case 5:
		MyMsg.data[0].Float = (float)cmd->x_position;
		// cout << "x_position = " << (float)cmd->x_position << endl;
		TxBuf[0] = FRAME_START;			  // ֡填充帧头
		TxBuf[1] = CODE_CONTROL_X_POSITION;    // 填充指令码：z轴运动
		TxBuf[2] = MyMsg.data[0].Byte[0];
		TxBuf[3] = MyMsg.data[0].Byte[1];
		TxBuf[4] = MyMsg.data[0].Byte[2];
		TxBuf[5] = MyMsg.data[0].Byte[3];
		TxBuf[FRAME_CHECK_SUM] = 0x00;
		TxBuf[FRAME_LENTH-1] = FRAME_END;   // ֡填充帧尾
		// for(int i = 0; i < 16;i++)
		// {
		// 	printf("%x ", TxBuf[i]);
		// }
		// printf("\r\n");
		ser.write(TxBuf, FRAME_LENTH);
		break;

	

	// 测试一次性发多个值
	// case 5:
	// 	// 发送Z轴转动指令
	// 	MyMsg.data[0].Float = (float)cmd->z_position;
	// 	cout << "z_position = " << (float)cmd->z_position << endl;
	// 	TxBuf[0] = FRAME_START;			  // ֡填充帧头
	// 	TxBuf[1] = CODE_CONTROL_Z_POSITION;    // 填充指令码：反馈里程计数据
	// 	TxBuf[2] = MyMsg.data[0].Byte[0];
	// 	TxBuf[3] = MyMsg.data[0].Byte[1];
	// 	TxBuf[4] = MyMsg.data[0].Byte[2];
	// 	TxBuf[5] = MyMsg.data[0].Byte[3];
	// 	TxBuf[FRAME_CHECK_SUM] = 0x00;
	// 	TxBuf[FRAME_LENTH-1] = FRAME_END;   // ֡填充帧尾
	// 	for(int i = 0; i < 16;i++)
	// 	{
	// 		printf("%x ", TxBuf[i]);
	// 	}
	// 	printf("\r\n");

	// 	ser.write(TxBuf, FRAME_LENTH);
	// 	// 发送Y轴转动指令
	// 	MyMsg.data[0].Float = (float)cmd->y_position;
	// 	cout << "y_position = " << (float)cmd->y_position << endl;
	// 	TxBuf[0] = FRAME_START;			  // ֡填充帧头
	// 	TxBuf[1] = CODE_CONTROL_Y_POSITION;    // 填充指令码：反馈里程计数据
	// 	TxBuf[2] = MyMsg.data[0].Byte[0];
	// 	TxBuf[3] = MyMsg.data[0].Byte[1];
	// 	TxBuf[4] = MyMsg.data[0].Byte[2];
	// 	TxBuf[5] = MyMsg.data[0].Byte[3];
	// 	TxBuf[FRAME_CHECK_SUM] = 0x00;
	// 	TxBuf[FRAME_LENTH-1] = FRAME_END;   // ֡填充帧尾
	// 	for(int i = 0; i < 16;i++)
	// 	{
	// 		printf("%x ", TxBuf[i]);
	// 	}
	// 	printf("\r\n");

	// 	ser.write(TxBuf, FRAME_LENTH);
	// 	break;

	default:
		break;
	}

}


int main(int argc, char** argv)
{
	string port = " ";
	int baudrate = 0;
	ros::init(argc, argv, "serial_node");
	ros::NodeHandle nh;
	nh.getParam("SerialPort", port);
	nh.getParam("Baudrate", baudrate);
	// 打开串口
	try
	{
		ser.setPort(port);
		ser.setBaudrate(baudrate);
		serial::Timeout to = serial::Timeout::simpleTimeout(1000);
		ser.setTimeout(to);
		ser.open();
	}
	catch(serial::IOException &e)
	{
		ROS_INFO_STREAM("Failed to open port ");
	}
	ROS_INFO_STREAM("Succeed to open port" );

	ros::Subscriber sub = nh.subscribe< plumbing_pub::car_control>("/car_control",10,callback);

    ros::spin();//循环读取接收的数据，并调用回调函数处理

    return 0;
}