#pragma once
#include <cstddef>
#include <string>
#include <iostream>
#include <fstream>
#include <cmath>
#include <cassert>
#include <algorithm>
#include <vector>
#include "TMC3.h"
#include "PCCPointSet.h"  // 添加点云头文件

//to do 
//修改QP的函数名称，应该是 setQP（）而不是change（）

using namespace std;

#define QS_MAX 63.0 / 64.0

struct TRCParameter {
  double m_geo_alpha;
  double m_geo_beta;
  double m_attr_alpha;
  double m_attr_beta;
};
//最大编码单元
struct TRCLCU {
  double m_framepoints;  //当前帧的点数
  int m_targetBits;  //目标比特数
  int m_actualBits;  //实际比特数
  double m_geometry_rate_ratio;
  double m_QS;       //当前帧的实际几何位置量化缩放
  int m_QP;          //当前帧的实际属性量化步长
  double m_PreGeobpp;    //当前帧的预测（目标）几何bpp
  double m_PreAttrbpp;   //当前帧的预测（目标）属性bpp
  double m_RealGeobpp;   //当前帧的真实几何bpp
  double m_RealAttrbpp;  //当前帧的真实属性bpp
  double m_Y_mean;       //当前帧的属性Y分量均值
  double m_Y_std;        // Y标准差
  double m_voxel_radius_vox16_std;  // 体素半径标准差_vox16
  double m_CBMV_geo_vox16_std;      // CBMV_几何_vox16_标准差
  TRCParameter m_RCParameter;  //当前帧的模型参数
};

//GOF级编码单元

struct TRCGOF {
  int m_startframeindex;
  int m_endframeindex;
  double m_targetbits;
  double m_geo_targetbits;
  double m_attr_targetbits;


  int m_GOFindex;
  double m_ratio_I_geo;  //I帧几何码率占比
  double m_ratio_I_attr;  //I帧属性码率占比
  double m_geo_total_ratio_GOF;      //GOF几何码率占比
};





class EncRCSeq {
public:
  EncRCSeq(
    int totalFrames,
    double targetBitrate,
    int frameRate,
    int gopsize,
    int att_mode,
    int pc_type,
    double preset_geometry_rate_ratio,
    bool is_inter);
  ~EncRCSeq()
  {
    delete[] m_SeqInfo;
    delete[] m_GOFInfo;

  }

public:
  //初始化码率信息
  void initSeqBitrateInfo(int m_totalFrames, TRCLCU* m_SeqInfo);

  //初始化GOF信息
  void initGOFInfo(int GOF_number);
  //编码后更新码率信息还有模型参数
  void updateSeqAfterFrame(int geobyte,int attrbyte);

  void cal_GOF_geo_attr_targetbits();

    //编码后更新码率信息还有模型参数
  void updateSeqAfterGOF();

  void updateSeqAfterFrame_inter(double geobyte, double attrbyte);
  void cal_targetbpp_inter_bpp();

  void setframepoints(int framepoints);
  //更新targetbits


  void update_targetBits();

  void cal_targetBpp();

  void calculate_Y_statistics(
    const pcc::PCCPointSet3& pointCloud, double& Y_mean, double& Y_std);

  double calculate_voxel_radius_std_vox16(const pcc::PCCPointSet3& pointCloud);

  double calculate_cbmv_geo_std_vox16(const pcc::PCCPointSet3& pointCloud);

  void cal_feature(const pcc::PCCPointSet3& pointCloud);

  void cal_attr_geo_beta();


  void update_frame_index()
  {
    m_framesLeft--;
    m_frameindex++;
  };


  //计算Qp和Qs
  void cal_QSandQP_intra();

  void cal_QSandQP_inter();

  void cal_QP();

  void updateAttrAfterGeo(int geobyte);

  void writeParamsToTxt(const int filePath);
  //


  double getQS() { return m_SeqInfo[m_frameindex].m_QS; }

  int getQP() { return m_SeqInfo[m_frameindex].m_QP; }



private:
  int m_totalFrames;
  double m_targetRate;
  int m_frameindex;
  int m_averageBits;
  int m_framesLeft;
  bool m_inter_flag;  //1开启帧间预测 0关闭
  int GOF_size;
  int m_GOFLeft;    //剩余GOF数
  int m_GOF_index;  //当前GOF索引，从0开始
  double m_para_beta_geo_P;
  double m_para_beta_geo_I;
  double m_para_beta_attr_P_negative;
  double m_para_beta_attr_I_negative;
  double m_bitsLeft;	
  double m_preset_geometry_rate_ratio;  //预设几何率比
  TRCLCU* m_SeqInfo;//每帧的编码信息
  TRCGOF* m_GOFInfo;        //每个GOF的编码信息
  int m_att_mode;            //属性模型 0 RAHT 1 pt(实际上在编码器中是2)
  int m_pc_type = 0;        //点云类型 0 10bit 1 11bit 
  double  m_para[2][2][2] = {
    {// 10bit
      {1.709443, -0.133593},  // or // beta_G// beta_a
      {2.201538, -0.2062}     // ori // beta_G// beta_a
      },
    {// 11bit
      {1.744195, -0.07801},  // or // beta_G// beta_a
      {1.96682, -0.1699}     // ori // beta_G// beta_a
    }
  };
  double m_allocation[2][4] = {
    {0.957312 ,- 0.294411, - 0.025041, 0.002375},  //or
    {0.930306 ,- 0.326862, - 0.069936, 0.047323}  //op
  };

};



struct RcPoint {
  double threshold;
  double QS;
  int QP;
};




template<typename T>  //变量上下界限制模板函数
T
clamp(T value, T min_value, T max_value)
{
  if (value < min_value) {
    return min_value;
  } else if (value > max_value) {
    return max_value;
  } else {
    return value;
  }
}









