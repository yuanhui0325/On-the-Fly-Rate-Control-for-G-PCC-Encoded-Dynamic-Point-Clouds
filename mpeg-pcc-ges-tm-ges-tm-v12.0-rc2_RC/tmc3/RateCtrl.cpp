#include "RateCtrl.h"
#include <unordered_map>
#include <random>

EncRCSeq::EncRCSeq(int totalFrames,
                   double targetBitrate,
                   int frameRate,
                   int gopsize,
                   int att_mode,
                   int pc_type,
                   double preset_geometry_rate_ratio,
  bool is_inter)
{
  m_att_mode = att_mode;
  m_pc_type = pc_type;
  m_totalFrames = totalFrames;
  m_targetRate = targetBitrate;
  GOF_size = gopsize;
  m_inter_flag = is_inter;
  int GOF_number = (totalFrames + GOF_size - 1) / GOF_size;// 向上取整

  m_GOFInfo = new TRCGOF[GOF_number];

  m_preset_geometry_rate_ratio = preset_geometry_rate_ratio;
  m_averageBits = (int)(1.0 * targetBitrate * 1000000 / frameRate + 0.5);
  m_framesLeft = totalFrames;
  m_GOFLeft = GOF_number;
  m_bitsLeft = 1.0 * totalFrames * targetBitrate * 1000000 / frameRate;

  m_SeqInfo =
    new TRCLCU[totalFrames + 1];  //多定义一帧，因为更新参数是更新下一帧的参数

  m_frameindex = 0;
  // 初始化码率信息
  initSeqBitrateInfo(m_totalFrames, m_SeqInfo);


  //初始化GOF信息

  initGOFInfo(GOF_number);
  m_GOF_index = 0;
};

void
EncRCSeq::initSeqBitrateInfo(int m_totalFrames, TRCLCU* m_SeqInfo)
{
  for (int i = 0; i < m_totalFrames; i++) {
    m_SeqInfo[i].m_actualBits = 0;
    m_SeqInfo[i].m_targetBits = m_averageBits;
    m_SeqInfo[i].m_QP = 30;
    m_SeqInfo[i].m_QS = 1.0;
    m_SeqInfo[i].m_framepoints = 1000;
    m_SeqInfo[i].m_PreAttrbpp = 0;;
    m_SeqInfo[i].m_PreGeobpp = 0;
    m_SeqInfo[i].m_RealAttrbpp = 0;
    m_SeqInfo[i].m_RealGeobpp = 0;
    m_SeqInfo[i].m_geometry_rate_ratio = 0.5;
    m_SeqInfo[i].m_Y_mean = 0;
    m_SeqInfo[i].m_RCParameter.m_geo_alpha = 0;
    m_SeqInfo[i].m_RCParameter.m_geo_beta = m_para[m_pc_type][0][0];
    m_SeqInfo[i].m_RCParameter.m_attr_alpha = 0;
    m_SeqInfo[i].m_RCParameter.m_attr_beta = m_para[m_pc_type][0][1];
    
  }
}


// if (i % 8 == 0) {  //I帧
//  m_SeqPara[i].m_geo_beta = m_para[m_pc_type][0][0];
//  m_SeqPara[i].m_attr_beta = m_para[m_pc_type][0][1];
//
//} else {
//  m_SeqPara[i].m_geo_beta = m_para[m_pc_type][1][0];
//  m_SeqPara[i].m_attr_beta = m_para[m_pc_type][1][1];
//}




void
EncRCSeq::initGOFInfo(int GOF_number)
{
  for (int i = 0; i < GOF_number; i++) {
  
      m_GOFInfo[i].m_startframeindex = i * GOF_size;
      m_GOFInfo[i].m_endframeindex =
        ((i + 1) * GOF_size - 1 < m_totalFrames)
        ? (i + 1) * GOF_size - 1
        : m_totalFrames - 1;
      m_GOFInfo[i].m_GOFindex = i;
      //gOF目标比特数等于平均值乘以帧数
      m_GOFInfo[i].m_targetbits = m_averageBits* (m_GOFInfo[i].m_endframeindex - m_GOFInfo[i].m_startframeindex + 1);
      m_GOFInfo[i].m_ratio_I_geo = 0.157;
      m_GOFInfo[i].m_ratio_I_attr = 0.8;
      m_GOFInfo[i].m_geo_total_ratio_GOF = 0.157;
      m_GOFInfo[i].m_geo_targetbits =
        m_GOFInfo[i].m_targetbits* m_GOFInfo[i].m_geo_total_ratio_GOF;
      m_GOFInfo[i].m_attr_targetbits = 
        m_GOFInfo[i].m_targetbits - m_GOFInfo[i].m_geo_targetbits;


  }

}

void
EncRCSeq::updateSeqAfterFrame(int geobyte, int attrbyte)
{
  //更新实际比特
  m_SeqInfo[m_frameindex].m_actualBits = (geobyte + attrbyte)*8;
  m_SeqInfo[m_frameindex].m_RealGeobpp =
    geobyte * 8 / m_SeqInfo[m_frameindex].m_framepoints;
  m_SeqInfo[m_frameindex].m_RealAttrbpp =
    attrbyte * 8 / m_SeqInfo[m_frameindex].m_framepoints;
  //几何模型参数
    double RG_real = m_SeqInfo[m_frameindex].m_RealGeobpp;
    double RG_pre = m_SeqInfo[m_frameindex].m_PreGeobpp;
    double next_geo_alpha = RG_real
      / pow(m_SeqInfo[m_frameindex].m_QS, m_SeqInfo[m_frameindex].m_RCParameter.m_geo_beta);
    m_SeqInfo[m_frameindex + 1].m_RCParameter.m_geo_alpha =
      clamp(
      next_geo_alpha,0.1,
      100.0);
    //属性模型参数
      double AGRR = m_SeqInfo[m_frameindex].m_RealAttrbpp
        / m_SeqInfo[m_frameindex].m_RealGeobpp;
      double next_attr_alpha = AGRR
        / (exp(
          m_SeqInfo[m_frameindex].m_RCParameter.m_attr_beta * m_SeqInfo[m_frameindex].m_QP));
      m_SeqInfo[m_frameindex + 1].m_RCParameter.m_attr_alpha =
        clamp(
        next_attr_alpha, 1.01,
        100000.0);

}

void
EncRCSeq::updateSeqAfterFrame_inter(double geobyte, double attrbyte)
{
  //更新实际比特
  m_SeqInfo[m_frameindex].m_actualBits = (geobyte + attrbyte) * 8;
  m_SeqInfo[m_frameindex].m_RealGeobpp =
    geobyte * 8 / m_SeqInfo[m_frameindex].m_framepoints;
  m_SeqInfo[m_frameindex].m_RealAttrbpp =
    attrbyte * 8 / m_SeqInfo[m_frameindex].m_framepoints;
  

  //属性模型参数
  //滑动窗口同时添加范围限制
  m_bitsLeft -= m_SeqInfo[m_frameindex].m_actualBits;

  // 判断当前帧类型
  bool isCurrentFrameI = (m_frameindex % GOF_size == 0);

  // 查找下一个同类型帧的索引
  int next_same_type_frame_idx = -1;

  if (isCurrentFrameI) {
    // I 帧：下一个 I 帧是下一个 GOP 的第一帧
    next_same_type_frame_idx = m_frameindex + GOF_size;
  } else {
    // P 帧：下一个 P 帧的查找逻辑
    int current_gof_index = m_frameindex / GOF_size;
    int pos_in_gof =
      m_frameindex % GOF_size;  // 当前帧在 GOP 中的位置 (1~GOF_size-1)

    if (pos_in_gof < GOF_size - 1) {
      // 当前 GOP 内还有 P 帧：下一帧就是下一个 P 帧
      next_same_type_frame_idx = m_frameindex + 1;
    } else {
      // 当前帧是当前 GOP 的最后一个 P 帧
      // 下一个同类型帧是下一个 GOP 的第一个 P 帧 (GOP_start + 1)
      next_same_type_frame_idx = (current_gof_index + 1) * GOF_size + 1;
    }
  }

  // 确保索引不越界
  if (
    next_same_type_frame_idx >= 0
    && next_same_type_frame_idx < m_totalFrames) {
    // 几何模型参数更新
    double RG_real = m_SeqInfo[m_frameindex].m_RealGeobpp;
    double next_geo_alpha = RG_real
      / pow(m_SeqInfo[m_frameindex].m_QS, m_SeqInfo[m_frameindex].m_RCParameter.m_geo_beta);

    m_SeqInfo[next_same_type_frame_idx].m_RCParameter.m_geo_alpha =
      clamp(next_geo_alpha, 0.1, 100.0);

    // 属性模型参数更新
    double AGRR = m_SeqInfo[m_frameindex].m_RealAttrbpp
      / m_SeqInfo[m_frameindex].m_RealGeobpp;
    double next_attr_alpha = AGRR
      / (exp(
        m_SeqInfo[m_frameindex].m_RCParameter.m_attr_beta * m_SeqInfo[m_frameindex].m_QP));

    m_SeqInfo[next_same_type_frame_idx].m_RCParameter.m_attr_alpha =
      clamp(next_attr_alpha, 1.01, 100000.0);
  } else {

      std::cout << "Index out of bounds error" << std::endl;
  }




}





void
EncRCSeq::cal_GOF_geo_attr_targetbits()
{
  if (m_frameindex != m_GOFInfo[m_GOF_index].m_startframeindex) {
  
  std::cout << "Index error" << std::endl;
    //system("pause");
  }
  double ratio= 0.9846
    - 0.042 * m_GOFInfo[m_GOF_index].m_targetbits
      / m_SeqInfo[m_GOFInfo[m_GOF_index].m_startframeindex].m_framepoints
    - 1.84 * m_SeqInfo[m_GOFInfo[m_GOF_index].m_startframeindex].m_framepoints
      * 0.00000001;

  m_GOFInfo[m_GOF_index].m_geo_total_ratio_GOF = clamp(ratio, 0.3, 0.95);

       m_GOFInfo[m_GOF_index].m_geo_targetbits = m_GOFInfo[m_GOF_index].m_targetbits
    * m_GOFInfo[m_GOF_index].m_geo_total_ratio_GOF;


       m_GOFInfo[m_GOF_index].m_geo_targetbits =
         std::max(m_GOFInfo[m_GOF_index].m_geo_targetbits,0.0);

  m_GOFInfo[m_GOF_index].m_attr_targetbits =
         m_GOFInfo[m_GOF_index].m_targetbits
         - m_GOFInfo[m_GOF_index].m_geo_targetbits;

  m_GOFInfo[m_GOF_index].m_attr_targetbits =
    std::max(m_GOFInfo[m_GOF_index].m_attr_targetbits, 0.0);


  std::cout << "m_GOFInfo[m_GOF_index].m_geo_total_ratio_GOF "
                 << m_GOFInfo[m_GOF_index].m_geo_total_ratio_GOF
                 << "     m_GOFInfo[m_GOF_index].m_geo_targetbits    "
                 << m_GOFInfo[m_GOF_index].m_geo_targetbits << std::endl;
}

void
EncRCSeq::updateSeqAfterGOF()
{
  if (m_GOF_index + 1 >= (m_totalFrames + GOF_size - 1) / GOF_size) {
    return;  // 已经是最后一个 GOF 了，不再更新“下一个 GOF”
  }

  m_GOFLeft--;
  m_GOF_index++;
  //计算下一个GOF的目标比特数
  int SW = 8;

  int next = m_GOF_index;
  int frames_in_next_gof =
    m_GOFInfo[next].m_endframeindex - m_GOFInfo[next].m_startframeindex + 1;

  double avg_bits_next = m_averageBits * frames_in_next_gof;
  if (frames_in_next_gof < GOF_size) {
    std::cout << "Last GOF has insufficient frames" << std::endl;
  }
     m_GOFInfo[m_GOF_index].m_targetbits = clamp(
    avg_bits_next + (m_bitsLeft - avg_bits_next * m_GOFLeft) / SW,
    avg_bits_next / 1.5, avg_bits_next * 1.5);
  std::cout << " m_GOFInfo[m_GOF_index].m_targetBits"
            << m_GOFInfo[m_GOF_index].m_targetbits << std::endl;

  std::cout << "m_averageBits * GOF_size" << m_averageBits * GOF_size
            << std::endl;

     std::cout << "m_GOF_index" << m_GOF_index << std::endl;
    
     //更新几何I帧比特占比，按照前一个GOF的实际情况调整
     if (m_GOF_index > 0) {
       double previous_GOF_geo_bits = 0;
       double previous_GOF_attr_bits = 0;
       for (int i = m_GOFInfo[m_GOF_index - 1].m_startframeindex;
            i <= m_GOFInfo[m_GOF_index - 1].m_endframeindex; i++) {
         previous_GOF_geo_bits +=
           m_SeqInfo[i].m_RealGeobpp * m_SeqInfo[i].m_framepoints;
         
       }
       double previous_geo_I_ratio =
         m_SeqInfo[m_GOFInfo[m_GOF_index - 1].m_startframeindex].m_RealGeobpp
         * m_SeqInfo[m_GOFInfo[m_GOF_index - 1].m_startframeindex]
             .m_framepoints
         / previous_GOF_geo_bits;

       m_GOFInfo[m_GOF_index].m_ratio_I_geo = clamp(previous_geo_I_ratio,0.12, 0.46);
       std::cout << "Update geometry I-frame bit ratio" << std::endl;
       for (int i = m_GOFInfo[m_GOF_index - 1].m_startframeindex;
            i <= m_GOFInfo[m_GOF_index - 1].m_endframeindex; i++) {
         previous_GOF_attr_bits +=
           m_SeqInfo[i].m_RealAttrbpp * m_SeqInfo[i].m_framepoints;
       }
       double previous_attr_I_ratio =
         m_SeqInfo[m_GOFInfo[m_GOF_index - 1].m_startframeindex].m_RealAttrbpp
         * m_SeqInfo[m_GOFInfo[m_GOF_index - 1].m_startframeindex]
             .m_framepoints
         / previous_GOF_attr_bits;

       m_GOFInfo[m_GOF_index].m_ratio_I_attr =
         clamp(previous_attr_I_ratio, 0.22, 0.95);


     }


}




void
EncRCSeq::cal_targetbpp_inter_bpp()
{
  //计算目标bpp
  if (m_frameindex == m_GOFInfo[m_GOF_index].m_startframeindex) {  //I帧
                                                                   //I帧 几何
    m_SeqInfo[m_frameindex].m_PreGeobpp =
      m_GOFInfo[m_GOF_index].m_geo_targetbits
      * m_GOFInfo[m_GOF_index].m_ratio_I_geo
      / m_SeqInfo[m_frameindex].m_framepoints;
    //I帧 属性
    double attr_I_ratio = 0.566
      + 0.308 * m_GOFInfo[m_GOF_index].m_geo_total_ratio_GOF
      - 9.85 * 0.00000001 * m_SeqInfo[m_frameindex].m_framepoints
      - 0.0368 * m_GOFInfo[m_GOF_index].m_targetbits
        / m_SeqInfo[m_GOFInfo[m_GOF_index].m_startframeindex].m_framepoints;

    attr_I_ratio = clamp(attr_I_ratio,0.22, 0.95);



    m_SeqInfo[m_frameindex].m_PreAttrbpp =
      m_GOFInfo[m_GOF_index].m_attr_targetbits * attr_I_ratio
      / m_SeqInfo[m_frameindex].m_framepoints;
     

  } else {  //P帧
    //p帧为剩余得比特平均分配到剩余帧上
    // 计算当前 GOF 中已编码的几何比特数
    double encoded_geo_bits = 0;
    for (int i = m_GOFInfo[m_GOF_index].m_startframeindex; i < m_frameindex;
         i++) {
      encoded_geo_bits +=
        m_SeqInfo[i].m_RealGeobpp * m_SeqInfo[i].m_framepoints;
    }
    // 计算 GOF 剩余几何比特数
    double remaining_geo_bits =
      m_GOFInfo[m_GOF_index].m_geo_targetbits - encoded_geo_bits;

    // 计算 GOF 剩余帧数
    int remaining_frames_in_GOF =
      m_GOFInfo[m_GOF_index].m_endframeindex - m_frameindex + 1;

    // P帧几何目标 bpp：剩余几何比特平均分配到剩余帧（包括当前帧）
    if (remaining_frames_in_GOF > 0) {
      m_SeqInfo[m_frameindex].m_PreGeobpp = clamp(
        remaining_geo_bits / remaining_frames_in_GOF
          / m_SeqInfo[m_frameindex].m_framepoints,
        m_SeqInfo[m_GOFInfo[m_GOF_index].m_startframeindex].m_PreGeobpp * 0.5,
        m_SeqInfo[m_GOFInfo[m_GOF_index].m_startframeindex].m_PreGeobpp * 2.0);
    } else {
      // 异常检测：剩余帧数为零，使用上一 GOF 的第一个 P 帧的几何 bpp 作为兜底
      std::cout << "Logic error" << std::endl;
      //system("pause");
      m_SeqInfo[m_frameindex].m_PreGeobpp =
        m_SeqInfo[m_GOFInfo[m_GOF_index].m_startframeindex].m_PreGeobpp * 0.5;
    }

    // 计算当前 GOF 中已编码的属性比特数
    double encoded_attr_bits = 0;
    for (int i = m_GOFInfo[m_GOF_index].m_startframeindex; i < m_frameindex;
         i++) {
      encoded_attr_bits +=
        m_SeqInfo[i].m_RealAttrbpp * m_SeqInfo[i].m_framepoints;
    }

    // 计算 GOF 剩余属性比特数
    double remaining_attr_bits =
      m_GOFInfo[m_GOF_index].m_attr_targetbits - encoded_attr_bits;

    // P帧属性目标 bpp：剩余属性比特平均分配到剩余帧（包括当前帧）
    if (remaining_frames_in_GOF > 0) {
      m_SeqInfo[m_frameindex].m_PreAttrbpp = remaining_attr_bits
        / remaining_frames_in_GOF / m_SeqInfo[m_frameindex].m_framepoints;

      m_SeqInfo[m_frameindex].m_PreAttrbpp = clamp(
        remaining_attr_bits / remaining_frames_in_GOF
          / m_SeqInfo[m_frameindex].m_framepoints,
        m_SeqInfo[m_GOFInfo[m_GOF_index].m_startframeindex].m_PreAttrbpp
          * 0.02,
        m_SeqInfo[m_GOFInfo[m_GOF_index].m_startframeindex].m_PreAttrbpp
          * 1.0);

    } else {
      // 异常检测：剩余帧数为零，使用上一 GOF 的第一个 P 帧的几何 bpp 作为兜底
      std::cout << "Logic error" << std::endl;
      double total_target_bpp = m_SeqInfo[m_frameindex].m_targetBits
        / m_SeqInfo[m_frameindex].m_framepoints;
      m_SeqInfo[m_frameindex].m_PreAttrbpp =
        total_target_bpp - m_SeqInfo[m_frameindex].m_PreGeobpp;
    }

    // 添加合理性约束，防止负值或过大值
    m_SeqInfo[m_frameindex].m_PreGeobpp =
      clamp(m_SeqInfo[m_frameindex].m_PreGeobpp, 0.001, 10.0);
    m_SeqInfo[m_frameindex].m_PreAttrbpp =
      clamp(m_SeqInfo[m_frameindex].m_PreAttrbpp, 0.001, 10.0);
  }


  m_SeqInfo[m_frameindex].m_targetBits =
    (m_SeqInfo[m_frameindex].m_PreGeobpp
     + m_SeqInfo[m_frameindex].m_PreAttrbpp)
    * m_SeqInfo[m_frameindex].m_framepoints;

   m_SeqInfo[m_frameindex].m_geometry_rate_ratio = m_SeqInfo[m_frameindex]
                                                    .m_PreGeobpp
    / (m_SeqInfo[m_frameindex].m_PreGeobpp
       + m_SeqInfo[m_frameindex].m_PreAttrbpp);


    //double Targetbpp = m_SeqInfo[m_frameindex].m_targetBits
    /// m_SeqInfo[m_frameindex].m_framepoints;  //

}


void
EncRCSeq::setframepoints(int framepoints)
{
  m_SeqInfo[m_frameindex].m_framepoints = framepoints;
}

void
EncRCSeq::update_targetBits()
{//滑动窗口同时添加范围限制
  m_bitsLeft -= m_SeqInfo[m_frameindex].m_actualBits;
  m_framesLeft--;
  m_frameindex++;
  int SW = 40;
  //m_SeqInfo[m_frameindex].m_targetBits =
  //  m_averageBits + (m_bitsLeft - m_averageBits*m_framesLeft) / SW;
  //滑动窗口平均法1 跟剩余值平均分配差不多
  m_SeqInfo[m_frameindex].m_targetBits = clamp(
    m_averageBits + (m_bitsLeft - m_averageBits * m_framesLeft) / SW,
    m_averageBits / 1.2,
    m_averageBits * 1.2);
}

void
EncRCSeq::cal_targetBpp()
{
  //计算目标bpp
  double Targetbpp = m_SeqInfo[m_frameindex].m_targetBits
    / m_SeqInfo[m_frameindex].m_framepoints;  //
  double GeometryBitrateRatio = 0.85;
  double point_divide = m_SeqInfo[m_frameindex].m_framepoints / 1000000.0;
  //码率分配
  GeometryBitrateRatio = m_allocation[m_att_mode][0]
    + m_allocation[m_att_mode][1] * Targetbpp
    + m_allocation[m_att_mode][2] * point_divide
    + m_allocation[m_att_mode][3] * Targetbpp * point_divide;

    //if (Targetbpp > 2) {
    //GeometryBitrateRatio = 0.2;
    //}

   if (point_divide < 0.4) {
     GeometryBitrateRatio = 0.9;
   }

   GeometryBitrateRatio = clamp(GeometryBitrateRatio, 0.3, 0.999);
   //如果预设了几何率比，则使用预设的几何率比
   if (m_preset_geometry_rate_ratio > 0) {
     GeometryBitrateRatio = m_preset_geometry_rate_ratio;
   }

  m_SeqInfo[m_frameindex].m_geometry_rate_ratio = GeometryBitrateRatio;
  m_SeqInfo[m_frameindex].m_PreGeobpp = Targetbpp * GeometryBitrateRatio;
  m_SeqInfo[m_frameindex].m_PreAttrbpp =
    Targetbpp - m_SeqInfo[m_frameindex].m_PreGeobpp;

}

void
EncRCSeq::calculate_Y_statistics(
  const pcc::PCCPointSet3& pointCloud, double& Y_mean, double& Y_std)
{
  Y_mean = 0.0;
  Y_std = 0.0;

  const size_t pointCount = pointCloud.getPointCount();
  if (pointCount == 0 || !pointCloud.hasColors())
    return;

  double sum = 0.0;
  for (size_t i = 0; i < pointCount; ++i) {
    const auto& color = pointCloud.getColor(i);
    sum += color[0];  // 直接取Y通道
  }
  Y_mean = sum / pointCount;

  double variance_sum = 0.0;
  for (size_t i = 0; i < pointCount; ++i) {
    const auto& color = pointCloud.getColor(i);
    double diff = color[0] - Y_mean;  // 直接取Y通道
    variance_sum += diff * diff;
  }
  Y_std = std::sqrt(variance_sum / pointCount);
}

double
EncRCSeq::calculate_voxel_radius_std_vox16(const pcc::PCCPointSet3& pointCloud)
{
  const size_t pointCount = pointCloud.getPointCount();
  if (pointCount == 0)
    return 0.0;

  const int voxelSize = 16;

  auto bbox = pointCloud.computeBoundingBox();
  double minPt[3] = {
    (double)bbox.min[0], (double)bbox.min[1], (double)bbox.min[2]};
  double range[3];
  for (int i = 0; i < 3; ++i) {
    range[i] = static_cast<double>(bbox.max[i] - bbox.min[i]);
    if (range[i] < 1e-6)
      range[i] = 1.0;
  }

  std::unordered_map<int64_t, std::vector<std::array<double, 3>>> voxelMap;

  for (size_t i = 0; i < pointCount; ++i) {
    const auto& pt = pointCloud[i];
    int vx = std::min(
      std::max((int)((pt[0] - minPt[0]) / range[0] * voxelSize), 0),
      voxelSize - 1);
    int vy = std::min(
      std::max((int)((pt[1] - minPt[1]) / range[1] * voxelSize), 0),
      voxelSize - 1);
    int vz = std::min(
      std::max((int)((pt[2] - minPt[2]) / range[2] * voxelSize), 0),
      voxelSize - 1);

    int64_t voxelId = (int64_t)vx + (int64_t)vy * voxelSize
      + (int64_t)vz * voxelSize * voxelSize;
    voxelMap[voxelId].push_back({(double)pt[0], (double)pt[1], (double)pt[2]});
  }

  std::vector<double> allRadius;
  allRadius.reserve(pointCount);

  for (auto& kv : voxelMap) {
    auto& pts = kv.second;
    if (pts.empty())
      continue;

    double cx = 0, cy = 0, cz = 0;
    for (const auto& p : pts) {
      cx += p[0];
      cy += p[1];
      cz += p[2];
    }
    double n = (double)pts.size();
    cx /= n;
    cy /= n;
    cz /= n;

    for (const auto& p : pts) {
      double dx = p[0] - cx, dy = p[1] - cy, dz = p[2] - cz;
      allRadius.push_back(std::sqrt(dx * dx + dy * dy + dz * dz));
    }
  }

  if (allRadius.empty())
    return 0.0;

  double sum = 0.0;
  for (double r : allRadius)
    sum += r;
  double mean = sum / allRadius.size();

  double variance = 0.0;
  for (double r : allRadius) {
    double diff = r - mean;
    variance += diff * diff;
  }
  return std::sqrt(variance / allRadius.size());
}

double
EncRCSeq::calculate_cbmv_geo_std_vox16(const pcc::PCCPointSet3& pointCloud)
{
  const size_t pointCount = pointCloud.getPointCount();
  if (pointCount == 0)
    return 0.0;

  const int voxelSize = 16;

  double cx = 0, cy = 0, cz = 0;
  for (size_t i = 0; i < pointCount; ++i) {
    const auto& pt = pointCloud[i];
    cx += pt[0];
    cy += pt[1];
    cz += pt[2];
  }
  double n = (double)pointCount;
  cx /= n;
  cy /= n;
  cz /= n;

  auto bbox = pointCloud.computeBoundingBox();
  double minPt[3] = {
    (double)bbox.min[0], (double)bbox.min[1], (double)bbox.min[2]};
  double range[3];
  for (int i = 0; i < 3; ++i) {
    range[i] = static_cast<double>(bbox.max[i] - bbox.min[i]);
    if (range[i] < 1e-6)
      range[i] = 1.0;
  }

  std::unordered_map<int64_t, std::vector<double>> voxelDistMap;

  for (size_t i = 0; i < pointCount; ++i) {
    const auto& pt = pointCloud[i];
    double dx = pt[0] - cx, dy = pt[1] - cy, dz = pt[2] - cz;
    double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

    int vx = std::min(
      std::max((int)((pt[0] - minPt[0]) / range[0] * voxelSize), 0),
      voxelSize - 1);
    int vy = std::min(
      std::max((int)((pt[1] - minPt[1]) / range[1] * voxelSize), 0),
      voxelSize - 1);
    int vz = std::min(
      std::max((int)((pt[2] - minPt[2]) / range[2] * voxelSize), 0),
      voxelSize - 1);

    int64_t voxelId = (int64_t)vx + (int64_t)vy * voxelSize
      + (int64_t)vz * voxelSize * voxelSize;
    voxelDistMap[voxelId].push_back(dist);
  }

  std::vector<double> blockStds;
  for (auto& kv : voxelDistMap) {
    auto& vals = kv.second;
    if (vals.size() < 2)
      continue;

    double sum = 0.0;
    for (double v : vals)
      sum += v;
    double mean = sum / vals.size();

    double variance = 0.0;
    for (double v : vals) {
      double diff = v - mean;
      variance += diff * diff;
    }
    blockStds.push_back(std::sqrt(variance / vals.size()));
  }

  if (blockStds.empty())
    return 0.0;

  double sum = 0.0;
  for (double s : blockStds)
    sum += s;
  double meanStd = sum / blockStds.size();

  double variance = 0.0;
  for (double s : blockStds) {
    double diff = s - meanStd;
    variance += diff * diff;
  }
  return std::sqrt(variance / blockStds.size());
}

void
EncRCSeq::cal_feature(const pcc::PCCPointSet3& pointCloud)
{
  const size_t pointCount = pointCloud.getPointCount();
  if (pointCount == 0) {
    return;
  }

  double Y_mean = 0.0, Y_std = 0.0;
  calculate_Y_statistics(pointCloud, Y_mean, Y_std);

  double voxel_radius_vox16_std = calculate_voxel_radius_std_vox16(pointCloud);
  double cbmv_geo_vox16_std = calculate_cbmv_geo_std_vox16(pointCloud);

  m_SeqInfo[m_frameindex].m_Y_mean = Y_mean;
  m_SeqInfo[m_frameindex].m_Y_std = Y_std;

  m_SeqInfo[m_frameindex].m_voxel_radius_vox16_std = voxel_radius_vox16_std;
  m_SeqInfo[m_frameindex].m_CBMV_geo_vox16_std = cbmv_geo_vox16_std;

  //std::cout << "Frame " << m_frameindex
  //          << ", Y_mean=" << Y_mean << ", Y_std=" << Y_std
  //          << ", voxel_radius_std=" << voxel_radius_vox16_std
  //          << ", cbmv_geo_std=" << cbmv_geo_vox16_std
  //          << std::endl;
}



void
EncRCSeq::cal_attr_geo_beta()
{
  auto& info = m_SeqInfo[m_frameindex];
  const double geo_std16 = info.m_CBMV_geo_vox16_std;
  const double vr_std16 = info.m_voxel_radius_vox16_std;
  const double y_mean = info.m_Y_mean;
  const double y_std = info.m_Y_std;
  double geo_b = 0.0;
  double attr_b = 0.0;


  if (m_inter_flag) {
    if (m_frameindex % GOF_size == 0) {  //I帧

      if (m_pc_type) {  //11bit
        geo_b =
          1.901042 + 0.037242 * geo_std16 - 0.036443 * vr_std16;
        attr_b =
          -0.174279 - 0.000167 * y_mean + 0.001743 * y_std;
        geo_b = clamp(geo_b, 1.72, 1.805);
        attr_b = clamp(attr_b, -0.10, -0.06);
      } else {//10bit
        geo_b =
          2.036402 - 0.207777 * geo_std16 + 0.112508 * vr_std16;
        attr_b =
          -0.040825 - 0.001152 * y_mean + 0.000450 * y_std;
        geo_b = clamp(geo_b, 1.70, 1.98);
        attr_b = clamp(attr_b, -0.159, -0.036);
      }



    } else {  //P帧
      if (m_pc_type) {  //11bit
        geo_b = 1.880511 + 0.015723* geo_std16 - 0.010429 * vr_std16;
        attr_b = -0.391269 + 0.000125 * y_mean + 0.003115 * y_std;
        geo_b = clamp(geo_b, 1.75, 2.206);
        attr_b = clamp(attr_b, -0.273, -0.069);
      } else {  //10bit
        geo_b = 2.361242 - 0.092216 * geo_std16 + 0.016843 * vr_std16;
        attr_b = -0.110682 - 0.001107 * y_mean - 0.000352 * y_std;
        geo_b = clamp(geo_b, 1.01, 2.43);
        attr_b = clamp(attr_b, -0.28, -0.01);
      }
    }
  } else {//帧内

      if (m_pc_type) {  //11bit
      geo_b = 1.901042 + 0.037242 * geo_std16 - 0.036443 * vr_std16;
      attr_b = -0.174279 - 0.000167 * y_mean + 0.001743 * y_std;
      geo_b = clamp(geo_b, 1.72, 1.805);
      attr_b = clamp(attr_b, -0.10, -0.06);
    } else {  //10bit
      geo_b = 2.036402 - 0.207777 * geo_std16 + 0.112508 * vr_std16;
      attr_b = -0.040825 - 0.001152 * y_mean + 0.000450 * y_std;
      geo_b = clamp(geo_b, 1.70, 1.98);
      attr_b = clamp(attr_b, -0.159, -0.036);
    }




  }



    m_SeqInfo[m_frameindex].m_RCParameter.m_geo_beta = geo_b;
  m_SeqInfo[m_frameindex].m_RCParameter.m_attr_beta = attr_b;


}




// 10bit 帧内 or
static const RcPoint RC10_INTRA[] = {
  {0.045, 0.125, 46}, {0.155, 0.25, 46},  {0.425, 0.5, 40},
  {0.805, 0.75, 34},  {1.295, 0.875, 28}, {1e9, 0.9375, 22},  // 兜底
};

// 11bit 帧内 or
static const RcPoint RC11_INTRA[] = {
  {0.011, 0.0625, 52}, {0.037, 0.125, 46}, {0.125, 0.25, 46},
  {0.353, 0.5, 40},    {0.669, 0.75, 34},  {1e9, 0.875, 28},
};

// 10bit 帧间 ori
static const RcPoint RC10_INTER[] = {
  {0.031, 0.125, 46}, {0.117, 0.25, 46},  {0.334, 0.5, 40},
  {0.641, 0.75, 34},  {1.044, 0.875, 28}, {1e9, 0.9375, 22},
};

// 11bit 帧间 ori
static const RcPoint RC11_INTER[] = {
  {0.009, 0.0625, 52}, {0.030, 0.125, 46}, {0.111, 0.25, 46},
  {0.326, 0.5, 40},    {0.636, 0.75, 34},  {1e9, 0.875, 28},
};






void
EncRCSeq::cal_QSandQP_intra()
{

  if (m_frameindex <1) {
    double Targetbpp =
      m_SeqInfo[m_frameindex].m_targetBits / m_SeqInfo[m_frameindex].m_framepoints;
       /* if (Targetbpp <= 0.03) {
          m_SeqInfo[m_frameindex].m_QS = 1.0/8;
          m_SeqInfo[m_frameindex].m_QP = 46;
        } else if (Targetbpp <= 0.06) {
          m_SeqInfo[m_frameindex].m_QS = 1.0 / 4;
          m_SeqInfo[m_frameindex].m_QP = 46;
        } else if (Targetbpp <= 0.2) {
          m_SeqInfo[m_frameindex].m_QS = 1.0 / 2;
          m_SeqInfo[m_frameindex].m_QP = 40;
        } else if (Targetbpp <= 0.5) {
          m_SeqInfo[m_frameindex].m_QS = 3.0 / 4;
          m_SeqInfo[m_frameindex].m_QP = 34;
        } else if (Targetbpp < 0.9) {
          m_SeqInfo[m_frameindex].m_QS = 7.0 / 8;
          m_SeqInfo[m_frameindex].m_QP = 28;
        } else {
          m_SeqInfo[m_frameindex].m_QS = 15.0 / 16;
          m_SeqInfo[m_frameindex].m_QP = 22;
        }*/
    const RcPoint* tbl;
    if (!m_inter_flag)  // or sheet
    {
      if (m_pc_type == 0) {
        tbl = RC10_INTRA;
      } else {
        tbl = RC11_INTRA;
      }
    } else  // ori sheet
    {
      if (m_pc_type == 0) {
        tbl = RC10_INTER;

      } else {
        tbl = RC11_INTER;

      }
    }



        for (int i = 0; i < 6; i++) {
            if (Targetbpp <= tbl[i].threshold) {
                m_SeqInfo[m_frameindex].m_QS = tbl[i].QS;
                m_SeqInfo[m_frameindex].m_QP = tbl[i].QP;
            return;
          }
        }


        return;
      }

    double QS = pow(
    m_SeqInfo[m_frameindex].m_PreGeobpp
        / m_SeqInfo[m_frameindex].m_RCParameter.m_geo_alpha,
      1.0 / m_SeqInfo[m_frameindex].m_RCParameter.m_geo_beta);

 //  1/512几何量化参数的精度
    double Multiplier_QS =0.001953125;  //测试结果是到这里，效果不会继续有提升了
    //帧级QS波动不超过0.2,避免质量突变,(改进)前5帧波动大，后面波动小
    QS = clamp(QS, m_SeqInfo[m_frameindex-1].m_QS-0.2, m_SeqInfo[m_frameindex-1].m_QS+0.2);
    QS = std::round(QS / Multiplier_QS)* Multiplier_QS;  //这里QS是某个值的倍数，这里做一个取整操作,

    m_SeqInfo[m_frameindex].m_QS = clamp(QS, 1.0 / 64.0, QS_MAX);
  

    int QP;
    //几何达到最大值后剩余bit分配给属性(改进)量化参数分开计算，编码完几何在计算属性
    //注意这里QS_MAX不是1
    if (m_SeqInfo[m_frameindex].m_QS == QS_MAX) {

        m_SeqInfo[m_frameindex].m_PreGeobpp = m_SeqInfo[m_frameindex].m_RCParameter.m_geo_alpha
        * pow(m_SeqInfo[m_frameindex].m_QS,
              m_SeqInfo[m_frameindex].m_RCParameter.m_geo_beta);
      //属性目标码率等于总目标码率减去几何目标码率
        m_SeqInfo[m_frameindex].m_PreAttrbpp =
          m_SeqInfo[m_frameindex].m_targetBits
            / m_SeqInfo[m_frameindex].m_framepoints
          - m_SeqInfo[m_frameindex].m_PreGeobpp;
    }

      double AGRR = m_SeqInfo[m_frameindex].m_PreAttrbpp
        / m_SeqInfo[m_frameindex].m_PreGeobpp;
      QP = round(
        log(AGRR / m_SeqInfo[m_frameindex].m_RCParameter.m_attr_alpha)
        / m_SeqInfo[m_frameindex].m_RCParameter.m_attr_beta);
 
    //帧级QP波动不超过3
     // (改进) 前5帧波动大，后面波动小
    QP = clamp(QP, m_SeqInfo[m_frameindex-1].m_QP-3 , m_SeqInfo[m_frameindex-1].m_QP+3 );

        m_SeqInfo[m_frameindex].m_QP = clamp(QP, 12, 55);

}

void
EncRCSeq::cal_QSandQP_inter()
{

   

  if (m_frameindex < 1) {
    double Targetbpp = m_SeqInfo[m_frameindex].m_targetBits
      / m_SeqInfo[m_frameindex].m_framepoints;
    const RcPoint* tbl;
    if (!m_inter_flag)  // or sheet
    {
      if (m_pc_type == 0) {
        tbl = RC10_INTRA;
      } else {
        tbl = RC11_INTRA;
      }
    } else  // ori sheet
    {
      if (m_pc_type == 0) {
        tbl = RC10_INTER;

      } else {
        tbl = RC11_INTER;
      }
    }

    for (int i = 0; i < 6; i++) {
      if (Targetbpp <= tbl[i].threshold) {
        m_SeqInfo[m_frameindex].m_QS = tbl[i].QS;
        m_SeqInfo[m_frameindex].m_QP = tbl[i].QP;
        return;
      }
    }

    return;
  }

  double QS = pow(
    m_SeqInfo[m_frameindex].m_PreGeobpp / m_SeqInfo[m_frameindex].m_RCParameter.m_geo_alpha,
    1.0 / m_SeqInfo[m_frameindex].m_RCParameter.m_geo_beta);
  double Multiplier_QS = 0.001953125;  //测试结果是到这里，效果不会继续有提升了

  QS = clamp(
    QS, m_SeqInfo[m_frameindex - 1].m_QS - 0.2,
    m_SeqInfo[m_frameindex - 1].m_QS + 0.2);
  QS = std::round(QS / Multiplier_QS)
    * Multiplier_QS;  //这里QS是某个值的倍数，这里做一个取整操作,
  if (m_frameindex < GOF_size) {
    QS = m_SeqInfo[0].m_QS;
  } 
  else {
    if ((m_frameindex - GOF_size) % GOF_size)  //p帧的情况
    {
      QS = m_SeqInfo
             [GOF_size * ((m_frameindex - GOF_size) / GOF_size) + GOF_size]
               .m_QS;
    }
  }

  m_SeqInfo[m_frameindex].m_QS = clamp(QS, 1.0 / 32.0, QS_MAX);

  int QP;
  //几何达到最大值后剩余bit分配给属性
  if (m_SeqInfo[m_frameindex].m_QS == QS_MAX) {
    m_SeqInfo[m_frameindex].m_PreGeobpp = m_SeqInfo[m_frameindex].m_RCParameter.m_geo_alpha
      * pow(m_SeqInfo[m_frameindex].m_QS, m_SeqInfo[m_frameindex].m_RCParameter.m_geo_beta);
    //属性目标码率等于总目标码率减去几何目标码率
    m_SeqInfo[m_frameindex].m_PreAttrbpp = m_SeqInfo[m_frameindex].m_targetBits
        / m_SeqInfo[m_frameindex].m_framepoints
      - m_SeqInfo[m_frameindex].m_PreGeobpp;
  }
  double AGRR =
    m_SeqInfo[m_frameindex].m_PreAttrbpp / m_SeqInfo[m_frameindex].m_PreGeobpp;
  QP = round(
    log(AGRR / m_SeqInfo[m_frameindex].m_RCParameter.m_attr_alpha)
    / m_SeqInfo[m_frameindex].m_RCParameter.m_attr_beta);

  //帧级QP波动不超过3
  QP = clamp(
    QP, m_SeqInfo[m_frameindex - 1].m_QP - 3,
    m_SeqInfo[m_frameindex - 1].m_QP + 3);
    m_SeqInfo[m_frameindex].m_QP = clamp(QP, 12, 55);


     //std::cout << "QPPPPPPPPP" << m_SeqInfo[m_frameindex].m_QP << std::endl;

}

void
EncRCSeq::cal_QP()
{
  if (m_frameindex < 1) {
    double Targetbpp = m_SeqInfo[m_frameindex].m_targetBits
      / m_SeqInfo[m_frameindex].m_framepoints;
    if (Targetbpp <= 0.03) {
      m_SeqInfo[m_frameindex].m_QP = 46;  //防止给太低了
    } else if (Targetbpp <= 0.06) {
      m_SeqInfo[m_frameindex].m_QP = 46;
    } else if (Targetbpp <= 0.2) {
      m_SeqInfo[m_frameindex].m_QP = 40;
    } else if (Targetbpp <= 0.5) {
      m_SeqInfo[m_frameindex].m_QP = 34;
    } else if (Targetbpp < 0.9) {
      m_SeqInfo[m_frameindex].m_QP = 28;
    } else {
      m_SeqInfo[m_frameindex].m_QP = 22;
    }
    return;
  }

  int QP;
  //编码完几何在计算属性目标码率
  double tar_attr_bpp = m_SeqInfo[m_frameindex].m_targetBits
      / m_SeqInfo[m_frameindex].m_framepoints
    - m_SeqInfo[m_frameindex].m_PreGeobpp;

 double tar_attr_bpp_fix= m_SeqInfo[m_frameindex].m_targetBits
        / m_SeqInfo[m_frameindex].m_framepoints
      - m_SeqInfo[m_frameindex].m_RealGeobpp;

 m_SeqInfo[m_frameindex].m_PreAttrbpp =
   clamp(tar_attr_bpp_fix, tar_attr_bpp * 0.8, tar_attr_bpp * 5);
 
  double AGRR =
    m_SeqInfo[m_frameindex].m_PreAttrbpp / m_SeqInfo[m_frameindex].m_RealGeobpp;
  QP = round(
    log(AGRR / m_SeqInfo[m_frameindex].m_RCParameter.m_attr_alpha)
    / m_SeqInfo[m_frameindex].m_RCParameter.m_attr_beta);

  //帧级QP波动不超过5
  //后续按照帧间结构分

  //、、、、、、、
  QP = clamp(
    QP, m_SeqInfo[m_frameindex - 1].m_QP - 5,
    m_SeqInfo[m_frameindex - 1].m_QP + 5);
  m_SeqInfo[m_frameindex].m_QP = clamp(QP, 12, 55);


}


void
EncRCSeq::updateAttrAfterGeo(int geobyte)
{
    //更新实际比特
  m_SeqInfo[m_frameindex].m_RealGeobpp =
    geobyte * 8 / m_SeqInfo[m_frameindex].m_framepoints;

}

void
EncRCSeq::writeParamsToTxt(const int filePath)
{
  std::string filePath_info = std::to_string(filePath) + "_"
    + std::to_string(m_targetRate) + " " + "Mbps.txt";

  std::ofstream outFile(
    filePath_info,
    std::ios::app);  // Append to file to ensure new rows are added
  if (!outFile.is_open()) {
    std::cerr << "Error: Cannot open file for writing: " << filePath_info
              << std::endl;
    return;
  }

  TRCLCU bitrateInfo = m_SeqInfo[m_frameindex];
  TRCParameter rcParam = m_SeqInfo[m_frameindex].m_RCParameter;

  // Write the EncodingBitrateInfo and RCParameter values in a single line, separated by space
  //把编码信息和参数写在一行，用空格分开
  outFile << bitrateInfo.m_framepoints << " " 
      << bitrateInfo.m_targetBits<< " " 
      << bitrateInfo.m_actualBits << " " 
      << m_SeqInfo[m_frameindex].m_targetBits
      / m_SeqInfo[m_frameindex].m_framepoints
          << " " 
      << bitrateInfo.m_geometry_rate_ratio << " "
      << bitrateInfo.m_PreGeobpp << " "
      << bitrateInfo.m_PreAttrbpp << " " 
      << bitrateInfo.m_RealGeobpp << " "
      << bitrateInfo.m_RealAttrbpp << " " 
      << bitrateInfo.m_QS << " "
      << bitrateInfo.m_QP << " "
      << rcParam.m_geo_alpha << " "
      << rcParam.m_geo_beta << " "
      << rcParam.m_attr_alpha << " "
      << rcParam.m_attr_beta << "\n";
  outFile.close();

}
