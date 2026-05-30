/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "LCD_i2c.h"
#include "motion.h"
#include "ik_move.h"
#include "tomato_api.h"
#include "core_cm3.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
CLCD_I2C_Name LCD;
uint8_t RX_Data[64];
void SystemClock_Config(void);

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Cờ điều khiển debug và biến phản hồi vị trí */
volatile uint8_t g_dbg_cmd_home=0,g_dbg_cmd_abort=0;
volatile float g_dbg_pos_d0=0,g_dbg_pos_d1=0,g_dbg_pos_d2=0,g_dbg_pos_d3=0;
volatile uint8_t g_dbg_axis=0,g_dbg_trigger=0,g_dbg_trigger4=0,g_dbg_move01=0,g_ik_move=0;
volatile float g_dbg_target=0,g_dbg_feed=0,g_dbg_feed01=0;
volatile float g_dbg_d0=0,g_dbg_d1=0,g_dbg_d2=0,g_dbg_d3=0;
volatile int g_ik_steps=0;
volatile float g_ik_y=0,g_ik_z=0,g_ik_feed=20,g_ik_cur_y=0,g_ik_cur_z=0;
volatile uint16_t g_dbg_grip=0;
volatile uint8_t g_dbg_grip_trigger=0;

/* Trợ giúp: Lấy tốc độ cho trục hoặc sử dụng mặc định */
static float dbg_get_feed(uint8_t a){
    if(g_dbg_feed>0)return g_dbg_feed;
    const float d[4]={DEFAULT_FEED_DOF0,DEFAULT_FEED_DOF1,DEFAULT_FEED_DOF2,DEFAULT_FEED_DOF3};
    return d[a<4?a:0];
}

/* Hệ thống nhận dạng cà chua: Lưu trữ vị trí và kích thước cà chua được phát hiện */
volatile uint16_t tm_x=0,tm_y=0,tm_size=0;
uint8_t motion_is = 0;

/* Define debug */
uint8_t move = 0;
uint8_t step_move = 0;
uint8_t dir = 0;
/* Macro đầu vào nút: Đọc trạng thái nút từ GPIO */
#define But1 (!HAL_GPIO_ReadPin(button1_GPIO_Port, button1_Pin))
#define But2 (!HAL_GPIO_ReadPin(button2_GPIO_Port, button2_Pin))
#define But3 (!HAL_GPIO_ReadPin(button3_GPIO_Port, button3_Pin))
#define CB   (!HAL_GPIO_ReadPin(cb_GPIO_Port, cb_Pin))

uint8_t val_but1, val_but2, val_but3, val_cb;
/* Cập nhật trạng thái nút và giá trị cảm biến nhận dạng cà chua */
void update_value(){
	val_but1 = But1;
	val_but2 = But2;
	val_but3 = But3;
	val_cb = CB;
	motion_is = motion_is_idle();
    tm_x=tomato_get_cx();
    tm_y=tomato_get_cy();
    tm_size=tomato_get_size();
}


typedef enum {
	FL_IDLE = 0,

	FL_Pre_dof1,
	FL_MOVE_DOF1,

	FL_Pre_dof0,
	FL_MOVE_DOF0,

	FL_Pre_z,
	FL_MOVE_Z,

	FL_pre_y,
	FL_MOVE_Y,

	FL_pre_th,
	FL_MOVE_TH,

	FL_done,
	FL_final,
}Robot_flow_tomato_t;
/* Trạng thái quy trình robot chính: Chuỗi chuyển động từ không hoạt động đến hoàn thành thu hoạch */
Robot_flow_tomato_t flow = FL_IDLE;
uint32_t timer_flow;



/* Hàm chuyển động ---------------------------------------------------- */
/* Vị trí mục tiêu cho phát hiện cà chua và định vị gripper */
uint16_t pos_xx =290; // tăng dần khi sang trái
uint16_t pos_yy = 250; // xuống dưới
uint16_t size = 13000;

/* Trạng thái chuyển động trục X: Quay base để canh chỉnh với cà chua */
enum{
	X_idle = 0,
	X_long,
	X_short,
	X_done
}state_move_x;

float last_d0 = 0;
uint8_t dbg_move_x = 0;
/* Chuyển động trục X: Quay base để định vị cây cà chua sang bên trái */
void move_x(){
	switch(state_move_x)
	{
		case X_idle:
			state_move_x = X_long;

			break;
		case X_long:
//			g_dbg_move01 = 1;
			g_dbg_trigger4 = 1;
			g_dbg_d1 = 90;
			g_dbg_d2 = 5;
			g_dbg_d3 = 15;
			g_dbg_d0 = 330;

			if(motion_is == 0)
			{
				state_move_x = X_short;
			}
			break;
		case X_short:			// check vị trí.
			if(tm_x >= pos_xx ){
				motion_abort();
				nha_kep();
				state_move_x = X_done;
			}

			break;
		case X_done:
			dbg_move_x = 0;
			state_move_x = X_idle;
			flow = FL_MOVE_Z;
			last_d0 = g_dbg_pos_d0;
			break;

		default:
			break;
	}
}

enum{
	Z_idle = 0,
	Z_long_up,
	Z_long_down,
	Z_prepare,
	Z_pre1,
	Z_short1,
	Z_done,
	Z_pre_down,
	Z_pre_up,
	Z_prepare_wait,
	Z_short2
}state_move_z;
/* Trạng thái chuyển động trục Z: Tiếp cận dọc và rút lại từ cà chua */

uint8_t dbg_move_z = 0;
/* Chuyển động trục Z: Tiếp cận và bắt cà chua theo chiều dọc */
void move_z()
{
	switch(state_move_z)
	{
	case Z_idle:
		state_move_z = Z_prepare ;

		break;

	case Z_prepare:
		g_ik_y = 65;
		g_ik_z = 80;
		g_ik_steps = 1;
		g_ik_move = 1;
		if(motion_is == 0){
			state_move_z = Z_pre1;
		}
		break;

	case Z_pre1:
		if(motion_is == 1){
			state_move_z = Z_prepare_wait;
		}
		break;

	case Z_prepare_wait:

		if(pos_yy > tm_y)
			{
				state_move_z = Z_pre_up;
			}else{
				state_move_z = Z_pre_down;
			}
		break;

	case Z_pre_down:
		g_ik_y = 65;
		g_ik_z = -10;
		g_ik_steps = 1;

		g_ik_move = 1;

		if(motion_is == 0){
			state_move_z = Z_short2;
		}
		break;
	case Z_long_down:

		break;

	case Z_pre_up:
		g_ik_y = 65;
		g_ik_z = 148;
		g_ik_steps = 1;
		g_ik_move = 1;

		if(motion_is == 0){
			state_move_z = Z_short1;
		}
		break;

	case Z_long_up:
//		g_ik_y = 65;
//		g_ik_z = 150;		// đưa lên cao nhất
//		g_ik_steps = 1;
//		g_ik_move = 1;
//
//		if(motion_is == 0){
//			state_move_z = Z_short;
//		}
		break;

	case Z_short1:		// check vị trí. // move up
		if(tm_y >= pos_yy - 5)
		{
			g_ik_z = g_ik_cur_z;
			nha_kep();
			motion_abort();
			state_move_z = Z_done;
		}
		break;

	case Z_short2:		// check vị trí. // move down.
		if(tm_y <= pos_yy + 5)
		{
			g_ik_z = g_ik_cur_z;
			nha_kep();
			motion_abort();
			state_move_z = Z_done;
		}
		break;

	case Z_done:
		dbg_move_z = 0;
		state_move_z = Z_idle;
		flow = FL_MOVE_Y;
		break;

	}
}

enum{
	Y_idle = 0,
	Y_move_in,
	Y_prepare,
	Y_prepare_shuter,
	Y_shuter,
	Y_prepare_move_out,
	Y_move_out,
	y_done
}state_move_y;
/* Trạng thái chuyển động trục Y: Tung gripper để nắm và kéo cà chua */
uint8_t dbg_move_y = 0;
uint32_t timer_kep = 0 ;

/* Chuyển động trục Y: Tung gripper để nắm và kéo cà chua */
void move_y()
{
	switch(state_move_y)
	{
	case Y_idle:
		state_move_y = Y_prepare;
		break;

	case Y_prepare:
		g_ik_y = 168;  // vươn xa nhất có thể.
		g_ik_steps = 1;
		g_ik_move = 1;
		if(motion_is == 0){
			state_move_y = Y_move_in;
			timer_kep = HAL_GetTick();
		}
		break;

	case Y_move_in :
		if(tm_size >= size || CB == 1)	// kiểm tra kích thước.
		{
			if(HAL_GetTick() - timer_kep >= 50){
				kep();
				motion_abort();
				g_ik_y = g_ik_cur_y;
				state_move_y = Y_prepare_shuter;
			}
		}else{
			timer_kep = HAL_GetTick();
			if(motion_is == 1)
			{
				kep();
				motion_abort();
				g_ik_y = g_ik_cur_y;
				state_move_y = Y_prepare_shuter;
			}
		}
		break;

	case Y_prepare_shuter:
		g_ik_z = g_ik_z - 10; // nhấc lên
		g_ik_steps = 1;
		g_ik_move = 1;
		if(motion_is == 0){
			state_move_y = Y_shuter;
		}
		break;

	case Y_shuter:
		if(motion_is == 1){
			state_move_y = Y_prepare_move_out;
		}
		break;

	case Y_prepare_move_out:
		g_ik_z = g_ik_z - 10;
		g_ik_y = 65;  // v�? vị trí chuẩn bị
		g_ik_steps = 1;
		g_ik_move = 1;
		if(motion_is == 0){
			state_move_y = Y_move_out;
		}
		break;

	case Y_move_out:
		if(motion_is == 1){
			state_move_y = y_done;
		}
		break;

	case y_done:
		dbg_move_y = 0;
		flow = FL_MOVE_TH;
		state_move_y = Y_idle;
		break;
	default:
		break;
	}
}

enum {
	TH_idle,
	TH_move,
	TH_delay,
	TH_nha,
	TH_home1,
	TH_home2,
	TH_home3,
	TH_home4
}thu_hoach_step;
/* Trạng thái chuỗi thu hoạch: Di chuyển, bắt và trở về nhà tay robot */
uint8_t dbg_thu_hoach = 0;
/* Chuỗi thu hoạch: Di chuyển đến vị trí thu hoạch, bắt và trở về nhà */
void thu_hoach(){

	switch(thu_hoach_step)
	{
	case TH_idle:
		g_dbg_d0 = 200;
		g_dbg_d1 = 120;
		g_dbg_d2 = 100;
		g_dbg_d3 = 105;
		g_dbg_trigger4 = 1;
		if(motion_is == 0){

			thu_hoach_step = TH_move;
		}
		break;

	case TH_move:
		if(motion_is == 1){
			thu_hoach_step = TH_delay;
		}
		break;

	case TH_delay:
		HAL_Delay(300);
		thu_hoach_step = TH_nha;
		break;

	case TH_nha:
		nha_kep();
		HAL_Delay(300);
		thu_hoach_step = TH_home1;
		break;

	case TH_home1:
		g_dbg_d0 = 200;
		g_dbg_d1 = 120;
		g_dbg_d2 = 0;
		g_dbg_d3 = 0;
		g_dbg_trigger4 = 1;
		if(motion_is == 0){
			thu_hoach_step = TH_home2;
		}
		break;

	case TH_home2:
		if(motion_is == 1){
			thu_hoach_step = TH_home3;
		}
		break;

	case TH_home3:
		g_dbg_d0 = last_d0;
		g_dbg_d1 = 90;
		g_dbg_d2 = 0;
		g_dbg_d3 = 0;
		g_dbg_trigger4 = 1;
		if(motion_is == 0){
			thu_hoach_step = TH_home4;
		}
		break;

	case TH_home4:
		if(motion_is == 1){
			flow = FL_done;
			dbg_thu_hoach = 0;
			thu_hoach_step = TH_idle;
		}
		break;


	default:
		break;

	}

}

/* Kích hoạt gripper: Đặt PWM để bóp */
void kep()
{
	g_dbg_grip = 1900;
	__HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_4,g_dbg_grip);
}

/* Mở gripper: Đặt PWM để mở */
void nha_kep()
{
	g_dbg_grip = 1600;
	__HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_4,g_dbg_grip);
}
/* Luồng ---------------------------------------------------- */

uint8_t dbg_flow = 0;
/* Luồng điều khiển robot chính: Điều phối chuỗi chuyển động cho thu hoạch */
void robot_flow()
{
	switch(flow)
	{
		case FL_IDLE:
			motion_home_all();

			flow = FL_Pre_dof1;
			break;
		case FL_Pre_dof1:
			g_dbg_trigger4 = 1;
			g_dbg_d1 = 90;
			g_dbg_d2 = 5;
			g_dbg_d3 = 15;
			if(motion_is == 0){
				flow =  FL_MOVE_DOF1;
			}
			break;

		case FL_MOVE_DOF1:
			if(motion_is == 1){
				flow =  FL_MOVE_DOF0;
			}
			break;

//		case FL_Pre_dof0:
//			dbg_move_x = 1;
//
//			break;

		case FL_MOVE_DOF0:

			dbg_move_x = 1;
			break;

		case FL_MOVE_Z:
			dbg_move_z = 1;
			break;

		case FL_MOVE_Y:
			dbg_move_y = 1;
			break;

		case FL_MOVE_TH:
			dbg_thu_hoach = 1;
			break;

		case FL_done:
			flow = FL_Pre_dof1;
//			dbg_flow = 0;
			break;

		default:
			break;
	}
}

/* Điều khiển trạng thái ------------------------------------------- */
typedef enum {
    TM_IDLE = 0,
	TM_HOME,


} TomatoState_t;
/* Trạng thái máy cà chua: Không hoạt động hoặc vị trí nhà */

TomatoState_t step = TM_IDLE;
uint32_t timer_TM = 0;
uint32_t timer_TM2  = 0;
/* Trình quản lý trạng thái máy cà chua: Xử lý trạng thái phát hiện cà chua và nhà */
void tomato_machine()
{
	switch(step){
		case TM_IDLE:

			break;

		default:
			break;
	}
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
/* Khởi tạo phần cứng, ngoại vi và chạy vòng lặp ứng dụng chính */
int main(void)
{


  /* USER CODE BEGIN 2 */
  HAL_Init();
  if(!(CoreDebug->DEMCR&CoreDebug_DEMCR_TRCENA_Msk))CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;DWT->CYCCNT=0;
  SystemClock_Config();
  MX_GPIO_Init();MX_DMA_Init();MX_I2C1_Init();MX_USART1_UART_Init();
  MX_TIM2_Init();MX_TIM3_Init();MX_TIM4_Init();MX_TIM5_Init();

  HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_4);HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_3);
  /* Bắt đầu nhận UART dựa trên DMA cho lệnh phát hiện cà chua */
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1,RX_Data,sizeof(RX_Data));
  HAL_GPIO_WritePin(STEP_CS_1_GPIO_Port,STEP_CS_1_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(STEP_CS_2_GPIO_Port,STEP_CS_2_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(STEP_CS_3_GPIO_Port,STEP_CS_3_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(STEP_CS_4_GPIO_Port,STEP_CS_4_Pin,GPIO_PIN_SET);
  /* Khởi tạo các dòng chọn chip động cơ bước */
  HAL_Delay(10);

  motion_init();
  /* Bắt đầu ngắt bộ hẹn giờ cho điều khiển động cơ bước và lập kế hoạch chuyển động */
  HAL_TIM_Base_Start_IT(&htim4);
  HAL_TIM_Base_Start_IT(&htim5);
  tomato_init();

  CLCD_I2C_Init(&LCD,&hi2c1,0x4e,16,2);CLCD_I2C_Clear(&LCD);
  CLCD_I2C_SetCursor(&LCD,0,0);CLCD_I2C_WriteString(&LCD,"Homing...       ");
  /* Thực hiện homing robot đến vị trí tham chiếu */
  motion_home_all();
  CLCD_I2C_SetCursor(&LCD,0,0);CLCD_I2C_WriteString(&LCD,"Home OK!        ");
  HAL_Delay(1000);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


     CLCD_I2C_Process(&LCD);
      /* Cập nhật giá trị cảm biến và nút theo thời gian thực */
      update_value();

      static uint32_t timer_2 = 0, timer_1 = 0;
      /* Nút 2: Khởi động lại MCU (giữ 30ms) */
      if(But2 == 1){
    	  if(HAL_GetTick() - timer_2 >= 30){
        	  NVIC_SystemReset();
    	  }
      }else{
    	  timer_2 = HAL_GetTick();
      }

      /* Nút 1: Bắt đầu chuỗi thu hoạch */
      if(But1 == 1){
    	  if(HAL_GetTick() - timer_1 >= 30){
    		  CLCD_I2C_SetCursor(&LCD,0,0);CLCD_I2C_WriteString(&LCD,"RUN         ");
    		  dbg_flow = 1;
    		  dbg_move_x = 0;
    		  dbg_move_y = 0;
    		  dbg_move_z = 0;
    		  dbg_thu_hoach = 0;

    		  state_move_x = X_idle;
    		  state_move_y = Y_idle;
    		  state_move_z = Z_idle;
    		  thu_hoach_step = TH_idle;
    	  }
      }else{
    	  timer_1 = HAL_GetTick();
      }

      /* Thực thi các máy trạng thái hoạt động cho chuyển động robot */
      if(dbg_flow == 1){
    	  robot_flow();
      }

      if(dbg_move_x == 1){
    	  move_x();
      }

      if(dbg_move_y == 1){
    	  move_y();
      }

      if(dbg_move_z == 1){
    	  move_z();
      }
      if(dbg_thu_hoach == 1){
    	  thu_hoach();
      }

      /* Đọc vị trí khớp hiện tại từ bộ điều khiển chuyển động */
      {float pos[NUM_DOF];motion_get_position(pos);
       g_dbg_pos_d0=pos[0];g_dbg_pos_d1=pos[1];g_dbg_pos_d2=pos[2];g_dbg_pos_d3=pos[3];}

      /* Đọc vị trí công cụ cuối hiện tại (toạ độ Y, Z) */
      {float dummy;ik_get_current_xyz(&dummy,(float*)&g_ik_cur_y,(float*)&g_ik_cur_z);

      /* Xử lý các lệnh điều khiển chuyển động */
      if(g_dbg_cmd_abort){g_dbg_cmd_abort=0;motion_abort();}
      if(g_dbg_cmd_home){g_dbg_cmd_home=0;motion_home_all();}

      if(g_dbg_grip_trigger){g_dbg_grip_trigger=0;__HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_4,g_dbg_grip);}

      /* Di chuyển hai khớp (DOF0, DOF1) đến vị trí mục tiêu */
      if(g_dbg_move01){g_dbg_move01=0;
         float pos[NUM_DOF];motion_get_position(pos);
         pos[0]=g_dbg_d0;pos[1]=g_dbg_d1;
         float feed[NUM_DOF]={g_dbg_feed01>0?g_dbg_feed01:DEFAULT_FEED_DOF0,
                              g_dbg_feed01>0?g_dbg_feed01:DEFAULT_FEED_DOF1,
                              DEFAULT_FEED_DOF2,DEFAULT_FEED_DOF3};
         motion_move_units(pos,feed);}

      /* Thực thi chuyển động công cụ cuối dựa trên IK */
      if(g_ik_move){g_ik_move=0;
         if(g_ik_steps<=0)ik_move_line_auto(0,g_ik_y,g_ik_z,1.0f,g_ik_feed);
         else ik_move_line(0,g_ik_y,g_ik_z,g_ik_steps,g_ik_feed);}

      /* Di chuyển một khớp (trục) đến vị trí mục tiêu */
      if(g_dbg_trigger){g_dbg_trigger=0;
         if(g_dbg_axis<NUM_DOF){
            float pos[NUM_DOF];motion_get_position(pos);
            pos[g_dbg_axis]=g_dbg_target;
            float feed[NUM_DOF]={DEFAULT_FEED_DOF0,DEFAULT_FEED_DOF1,DEFAULT_FEED_DOF2,DEFAULT_FEED_DOF3};
            feed[g_dbg_axis]=dbg_get_feed(g_dbg_axis);
            motion_move_units(pos,feed);
         }
      }

      /* Di chuyển tất cả bốn khớp đồng thời đến vị trí mục tiêu */
      if(g_dbg_trigger4){g_dbg_trigger4=0;
         float pos[NUM_DOF]={g_dbg_d0,g_dbg_d1,g_dbg_d2,g_dbg_d3};
         float feed[NUM_DOF]={dbg_get_feed(0),dbg_get_feed(1),dbg_get_feed(2),dbg_get_feed(3)};
         motion_move_units(pos,feed);}

  }
  /* USER CODE END 3 */
}

/* Cấu hình đồng hồ hệ thống: Thiết lập HSE, PLL và bộ chia đồng hồ cho hoạt động 72MHz */
void SystemClock_Config(void){
  RCC_OscInitTypeDef RCC_OscInitStruct={0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct={0};
  RCC_OscInitStruct.OscillatorType=RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState=RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue=RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState=RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState=RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource=RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL=RCC_PLL_MUL9;
  if(HAL_RCC_OscConfig(&RCC_OscInitStruct)!=HAL_OK)Error_Handler();
  RCC_ClkInitStruct.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider=RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider=RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider=RCC_HCLK_DIV1;
  if(HAL_RCC_ClockConfig(&RCC_ClkInitStruct,FLASH_LATENCY_2)!=HAL_OK)Error_Handler();
}

/* Callback hoàn thành truyền I2C: Xử lý hoàn thành truyền DMA LCD */
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c){
    if(hi2c==LCD.I2C)CLCD_I2C_DMA_TxCpltCallback(&LCD);
}

/* Callback ngắt bộ hẹn giờ: Thực thi điều khiển động cơ bước và lập kế hoạch chuyển động */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
    if(htim->Instance==TIM4)motion_stepper_isr();
    else if(htim->Instance==TIM5)motion_planner_tick();
}

/* Callback hoàn thành nhận UART: Phân tích và xử lý lệnh phát hiện cà chua */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t Size){
    if(huart->Instance==huart1.Instance){
        tomato_parse_uart(RX_Data,Size);
        HAL_UART_DMAStop(&huart1);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1,RX_Data,sizeof(RX_Data));
        __HAL_DMA_DISABLE_IT(huart->hdmarx,DMA_IT_HT);
    }
}

void Error_Handler(void){__disable_irq();while(1){}}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file,uint32_t line){}
#endif
