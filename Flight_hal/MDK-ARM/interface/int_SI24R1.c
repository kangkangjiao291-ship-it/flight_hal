#include "int_SI24R1.h"
//定义了一个静态的发送地址  发送地址与接收地址相同
uint8_t  TX_ADDRESS[TX_ADR_WIDTH] = {0x0A,0x01,0x05,0x0E,0x01};  // ����һ����̬���͵�ַ

//SPI读写一个字节  写入的字节是传入的参数  读取的字节是返回值
static uint8_t SPI_RW(uint8_t byte)
{
	uint8_t rx_data = 0;
       HAL_SPI_TransmitReceive (&hspi1,&byte,&rx_data,1,1000);         
       return(rx_data);
}





/********************************************************
�������ܣ�д�Ĵ�����ֵ�����ֽڣ�                
��ڲ�����reg:�Ĵ���ӳ���ַ����ʽ��WRITE_REG��reg��
					value:�Ĵ�����ֵ
����  ֵ��״̬�Ĵ�����ֵ
*********************************************************/
uint8_t Int_SI24R1_Write_Reg(uint8_t reg, uint8_t value)

{
	uint8_t status;

	CS_LOW;             
	status = SPI_RW(reg);				
	SPI_RW(value);
	CS_HIGH; 
	
	return(status);
}


/********************************************************
�������ܣ�д�Ĵ�����ֵ�����ֽڣ�                  
��ڲ�����reg:�Ĵ���ӳ���ַ����ʽ��WRITE_REG��reg��
					pBuf:д�����׵�ַ
					size:д�����ֽ���
����  ֵ��״̬�Ĵ�����ֵ
*********************************************************/
uint8_t Int_SI24R1_Write_Buf(uint8_t reg, const uint8_t *pBuf, uint8_t size)
{
	uint8_t status,byte_ctr;

  CS_LOW ;                                  			
  status = SPI_RW(reg);                          
  for(byte_ctr=0; byte_ctr<size; byte_ctr++)  
     {
       SPI_RW(*pBuf++);
	 }
    
  CS_HIGH ;                                   	

  return(status);       
}							  					   


/********************************************************
�������ܣ���ȡ�Ĵ�����ֵ�����ֽڣ�                  
��ڲ�����reg:�Ĵ���ӳ���ַ����ʽ��READ_REG��reg��
����  ֵ���Ĵ���ֵ
*********************************************************/
uint8_t Int_SI24R1_Read_Reg(uint8_t reg)
{
 	uint8_t value;

	CS_LOW;    
	SPI_RW(reg);			
	value = SPI_RW(0);
	CS_HIGH;             

	return(value);
}


/********************************************************
�������ܣ���ȡ�Ĵ�����ֵ�����ֽڣ�                  
��ڲ�����reg:�Ĵ���ӳ���ַ��READ_REG��reg��
					pBuf:���ջ��������׵�ַ
					size:��ȡ�ֽ���
����  ֵ��״̬�Ĵ�����ֵ
*********************************************************/
uint8_t Int_SI24R1_Read_Buf(uint8_t reg, uint8_t *pBuf, uint8_t size)
{
	uint8_t status,byte_ctr;

  CS_LOW;                                       
  status = SPI_RW(reg);                           
  for(byte_ctr=0;byte_ctr<size;byte_ctr++)
  {
	 pBuf[byte_ctr] = SPI_RW(0);                   //��ȡ���ݣ����ֽ���ǰ
  }
   
  CS_HIGH;                                     

  return(status);    
}


/********************************************************
�������ܣ�SI24R1����ģʽ��ʼ��                      
��ڲ�������
����  ֵ����
*********************************************************/
void Int_SI24R1_RX_Mode(void)
{
	ce_Low;
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH);	// �����豸����ͨ��0ʹ�úͷ����豸��ͬ�ķ��͵�ַ
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);               						// ʹ�ܽ���ͨ��0�Զ�Ӧ��
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);           						// ʹ�ܽ���ͨ��0
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, 40);                 						// ѡ����Ƶͨ��0x40
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RX_PW_P0, TX_PLOAD_WIDTH);  						// ����ͨ��0ѡ��ͷ���ͨ����ͬ��Ч���ݿ���
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x06);            						// ���ݴ�����2Mbps�����书��7dBm
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0f);              						// CRCʹ�ܣ�16λCRCУ�飬�ϵ磬����ģʽ
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, 0xff);  												//������е��жϱ�־λ
	ce_High;                                           				
						// ����CE���������豸
}						


/********************************************************
�������ܣ�SI24R1����ģʽ��ʼ��                      
��ڲ�������
����  ֵ����
*********************************************************/
void Int_SI24R1_TX_Mode(void)
{
	ce_Low;
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + TX_ADDR, TX_ADDRESS, TX_ADR_WIDTH);     // д�뷢�͵�ַ
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH);  // Ϊ��Ӧ������豸������ͨ��0��ַ�ͷ��͵�ַ��ͬ

	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);       											// ʹ�ܽ���ͨ��0�Զ�Ӧ��
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);   											// ʹ�ܽ���ͨ��0
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + SETUP_RETR, 0x0a);  											// �Զ��ط���ʱ�ȴ�250us+86us���Զ��ط�10��
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, 40);         											// ѡ����Ƶͨ��0x40
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x06);    											// ���ݴ�����2Mbps�����书��7dBm
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0e);      											// CRCʹ�ܣ�16λCRCУ�飬�ϵ�
	ce_High;
}


/********************************************************
�������ܣ���ȡ��������                       
��ڲ�����rxbuf:�������ݴ���׵�ַ
����  ֵ��0:���յ�����
          1:û�н��յ�����
*********************************************************/
uint8_t Int_SI24R1_RxPacket(uint8_t *rxbuf)
{
	uint8_t state;
	state = Int_SI24R1_Read_Reg(STATUS);  			                 //��ȡ״̬�Ĵ�����ֵ    	  
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG+STATUS,state);               //���RX_DS�жϱ�־

	if(state & RX_DR)								                           //���յ�����
	{
		Int_SI24R1_Read_Buf(RD_RX_PLOAD,rxbuf,TX_PLOAD_WIDTH);     //��ȡ����
		Int_SI24R1_Write_Reg(FLUSH_RX,0xff);					              //���RX FIFO�Ĵ���
		return 0; 
	}	   
	return 1;                                                   //û�յ��κ�����
}


/********************************************************
�������ܣ�����һ�����ݰ�                      
��ڲ�����txbuf:Ҫ���͵�����
����  ֵ��0x10:�ﵽ����ط�����������ʧ�� 
          返回0发送成功
		  返回1发送失败       
                        
*********************************************************/
uint8_t Int_SI24R1_TxPacket(uint8_t *txbuf)
{
	uint8_t state;
	ce_Low;																										  //CE���ͣ�ʹ��SI24R1����
  Int_SI24R1_Write_Buf(WR_TX_PLOAD, txbuf, TX_PLOAD_WIDTH);	    //д���ݵ�TX FIFO,32���ֽ�
 	ce_High;																										  //CE�øߣ�ʹ�ܷ���	   
	
	//没有使用中断判断发送是否完成    使用轮询读取状态标志位
	//while(IRQ == 1);																				  //�ȴ��������
	state = Int_SI24R1_Read_Reg(STATUS);  											  //��ȡ״̬�Ĵ�����ֵ	 
	while(((state & TX_DS)==0)&&((state & MAX_RT)==0))
	{
		state = Int_SI24R1_Read_Reg(STATUS);  											  //��ȡ״̬�Ĵ�����ֵ	 
         vTaskDelay(1);
	}
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG+STATUS, state); 								//���TX_DS��MAX_RT�жϱ�־
	if(state&MAX_RT)																			    //�ﵽ����ط�����
	{
		Int_SI24R1_Write_Reg(FLUSH_TX,0xff);										    //���TX FIFO�Ĵ��� 
		return 1; 
	}
	if(state&TX_DS)																			      //�������
	{
		return 0;
	}
	return 1;																						  //ʧ
}

uint8_t  SI24R1_Rx_buff[5]={0};

//自主校验写入数据是否正确   
//  0:校验通过 1:校验不通过
uint8_t  Int_SI24R1_Check(void)
{

	
   //1.测试SPI通讯能够正常读写寄存器
   //SI24R1芯片需要先读取一次 寄存器 才能正常工作
    Int_SI24R1_Read_Buf(SI24R1_READ_REG + TX_ADDR, SI24R1_Rx_buff, TX_ADR_WIDTH);
   //1.1写入发送地址
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + TX_ADDR, TX_ADDRESS, TX_ADR_WIDTH);

	//1.2读取同样的数据
    Int_SI24R1_Read_Buf(SI24R1_READ_REG + TX_ADDR, SI24R1_Rx_buff, TX_ADR_WIDTH);
    //1.3校验数据是否正确
	for(uint8_t i=0;i<TX_ADR_WIDTH;i++)
	{
		if(SI24R1_Rx_buff[i]!=TX_ADDRESS[i])
		{
			return 1;
		}
	}
	return 0;
}
//硬件接口层SI24R1初始化
void INT_SI24R1_Init(void)
{
	//上电延时200ms
	HAL_Delay(200);
	//校验检测
	while(Int_SI24R1_Check()==1)
	{
		HAL_Delay(10);//间隔10ms
	}
  
	//设置默认状态为接收模式   每次发送数据后都需要重新设置为发送模式
	Int_SI24R1_RX_Mode();
	debug_printf("SI24R1 init success\n");
}
