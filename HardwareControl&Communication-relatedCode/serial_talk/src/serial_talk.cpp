#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <serial/serial.h>
#include <geometry_msgs/msg/twist.hpp>
//#include <new_path_follow/tk_gui.h>
using namespace std;
using std::placeholders::_1;
// 协议相关定义
#define FRAME_LENTH               16    // 协议帧长度
#define FRAME_START               0x03  // 协议帧帧头
// #define FRAME_CHECK_NUM            9    // 需要校验的字节数
#define FILL_VALUE                0x00  // 填充值

#define CODE_CONTROL_SPEED        0x08  // 底盘控制  速度控制



unsigned char TxBuf[FRAME_LENTH];


//typedef类型定义
//共用体类型(Union结构)，用来自定义可以灵活变更的数据结构
//union 共用体类型名称{
//    数据类型 成员名1;
//    数据类型 成员名2;
//};
// typedef union {
//   uint8_t    Byte[4];
//   int8_t   int8_t;
// }Format_UnionTypedef;

//结构体(struct)
//构建一个结构体类型的一般格式：
//struct 结构体名{ 
//    数据类型1 成员名1;   //分号结尾
//    数据类型2 成员名2; 
//};                    //注意最后有一个分号
// typedef struct {
//   uint8_t Code ;  	
//   Format_UnionTypedef data[3];//数据帧有3个参数
// }MSG_TypeDef;

// MSG_TypeDef MyMsg;      //定义消息类型

serial::Serial ser;

void callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
	for (int i = 0; i < FRAME_LENTH; i++)
	{
	  TxBuf[i] = FILL_VALUE; // 帧字节填充 0x55
    }
	int x = (int)msg->linear.x;
	int y = (int)msg->linear.y;
	int z = (int)msg->linear.z;
	// 填入转角
	// MyMsg.data[0].int8_t =(int)msg->angular.z; //结构体中第0个参数用于传递角度值
	//printf("angle = %f, speed = %f", MyMsg.data[0].Float, cmd->speed);
	cout << "x = " << x << endl;//显示angle的值
	TxBuf[0] = FRAME_START;			  // ֡填充帧头
	TxBuf[1] = 0;
	TxBuf[2] = x & 0xff;  //填入结构体中第0个参数的第0个字节
  	TxBuf[3] = (char)((x>>8) & 0xff);  //填入结构体中第0个参数的第1个字节
  	// TxBuf[7] = MyMsg.data[0].Byte[2];  //填入结构体中第0个参数的第2个字节
  	// TxBuf[8] = MyMsg.data[0].Byte[3];  //填入结构体中第0个参数的第3个字节
	// 填入速度
	// MyMsg.data[1].int8_t = (int)msg->linear.x;//结构体中第1个参数用于传递速度值
	cout << "y = " << y<< endl;//显示速度的值
	TxBuf[4] = y & 0xff;   //填入结构体中第1个参数的第0个字节
  	TxBuf[5] =  (char)((y>>8) & 0xff);   //填入结构体中第1个参数的第1个字节
  	// TxBuf[3] = MyMsg.data[1].Byte[2];   //填入结构体中第1个参数的第2个字节
  	// TxBuf[4] = MyMsg.data[1].Byte[3];   //填入结构体中第1个参数的第3个字节
	cout << "z = " << z<< endl;//显示速度的值
	TxBuf[6] = z & 0xff;   //填入结构体中第1个参数的第0个字节
  	TxBuf[7] =  (char)((y>>8) & 0xff);   //填入结构体中第1个参数的第1个字节
	
	// //CRC16
	// unsigned short CRC_16 = 0xffff;//将crc存储器初始化为0xFFFF
	// unsigned short change = 0;

	// for(int n = 0; n < 9; n++)       //拿出要校验的数据
	// {
	// 	CRC_16 = CRC_16 ^ TxBuf[n];  //CRC寄存器与校验位进行异或
	// 	for(int i = 0; i < 8; i++)   //重复右移8次，这样整个8位数据全部进行了处理
	// 	{
	// 		if(CRC_16 & 0x01)        //如果移出的为1
	// 		{
	// 			CRC_16 = CRC_16 >> 1;  //
	// 			CRC_16 = CRC_16 ^ 0xa001;//CRC寄存器与多项式A001进行异或(A001:1010 0000 0000 0001)
	// 		}else                    //如果移出的为0
	// 		{
	// 			CRC_16 = CRC_16 >> 1;//把CRC寄存器的内容右移一位，用0填补高位
	// 		}
	// 	}
	// }
	// //计算完成后，得到的16位CRC寄存器的高、低字节进行交换
	// change = CRC_16 >> 8;
	// CRC_16 = change | (CRC_16 << 8);
	// //CRC16有高低两个字节，用0xff把CRC16拆成高字节和低字节[原理:0x00ff&0xabcd=0x00cd]
	// //>>：二进制右移运算符。将一个数的各二进制位全部右移若干位，正数左补 0，负数左补 1，右边丢弃
	// //&如果两个相应的位都为1，则结果为1，否则为0。
	// char CRC16_H = (unsigned char)(CRC_16 >> 8);//高8位[右移两位后0xabcd变成0x00ab，右移后00补高位，得到0xab一个字节的CRC16高八位]
	// char CRC16_L = (unsigned char)(CRC_16&0xff);//低8位[0xffff&任何数都等于他本身0xffff&0xabcd=0xabcd]
	// //
	// TxBuf[9] = CRC16_H;
	TxBuf[15] = 0x2f;
	// 将串口输出的数据（TxBuf[i]）显示出来
	for(int i = 0; i < 16;i++)
	{
		printf("%x ", TxBuf[i]);
	}
	printf("\r\n");

    ser.write(TxBuf, FRAME_LENTH); //写转角

}

int main(int argc, char** argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<rclcpp::Node>("serial_talk");
	// 订阅控制消息
	// 打开串口
	try
	{
		ser.setPort("/dev/ttyUSB1");
		ser.setBaudrate(9600);
		serial::Timeout to = serial::Timeout::simpleTimeout(1000);
		ser.setTimeout(to);
		ser.open();
	}

	catch(serial::IOException &e) //显示串口打开情况
	{
		RCLCPP_INFO_STREAM(node->get_logger(),"Failed to open port ");
	}
	RCLCPP_INFO_STREAM(node->get_logger(),"Succeed to open port" );

	auto Subscriber_sub = node->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel",1,callback);//订阅Twist消息
	

    rclcpp::spin(node);//循环读取接收的数据，并调用回调函数处理
	rclcpp::shutdown();
    return 0;
}