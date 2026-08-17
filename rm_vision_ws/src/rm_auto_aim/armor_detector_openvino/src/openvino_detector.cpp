#include <algorithm>
#include <cmath>
#include <iostream>

#include "armor_detector_openvino/detector_openvino.hpp"
#include "armor_detector_openvino/detector_openvino.hpp"

namespace rm_auto_aim
{

static const int INPUT_W = 640;        // Width of input
static const int INPUT_H = 640;        // Height of input
static constexpr int NUM_CLASSES = 9;  // Number of classes
static constexpr int NUM_COLORS = 4;   // Number of color
static constexpr float MERGE_CONF_ERROR = 0.15;
static constexpr float MERGE_MIN_IOU = 0.9;

static inline float sigmoid(float x)
{
    return x >= 0.0f ? 1.0f / (1.0f + std::exp(-x)) : std::exp(x) / (1.0f + std::exp(x));
}

static ArmorColor decode_color(int color_id)
{
    // Reference model order: red, blue, gray/none, purple.
    switch (color_id) {
        case 0:
            return ArmorColor::BLUE;
        case 1:
            return ArmorColor::RED;
        case 2:
            return ArmorColor::NONE;
        case 3:
            return ArmorColor::PURPLE;
        default:
            return ArmorColor::NONE;
    }
}

//get the transform_matrix and the current image shape 416x416
//可优化部分：除法改乘法，输出值用引用,复用分配内存
[[maybe_unused]] static void letterbox(
    const cv::Mat & img, cv::Mat & resized_img, cv::Mat & output_img, Eigen::Matrix3f & transform_matrix,
    const std::vector<int> & new_shape = {INPUT_W, INPUT_H})
{
    // Get current image shape [height, width

    int img_h = img.rows;
    int img_w = img.cols;

    // Compute scale ratio(new / old) and target resized shape
    float scale = std::min(new_shape[1] * 1.0 / img_h, new_shape[0] * 1.0 / img_w);
    int resize_h = static_cast<int>(round(img_h * scale));
    int resize_w = static_cast<int>(round(img_w * scale));

     //Compute padding
    int pad_h = new_shape[1] - resize_h;
    int pad_w = new_shape[0] - resize_w;

    //优化为复用内存
    cv::resize(img, resized_img, cv::Size(resize_w, resize_h));

    //divide padding into 2 sides
    float half_h = pad_h * 1.0 / 2;
    float half_w = pad_w * 1.0 / 2;
    //可能出现上下填充不一致
    int top = static_cast<int>(round(half_h - 0.1));
    int bottom = static_cast<int>(round(half_h + 0.1));
    int left = static_cast<int>(round(half_w - 0.1));
    int right = static_cast<int>(round(half_w + 0.1));

    //Compute point transform_matrix
    //orginal_x = (x - half_x) / scale
    transform_matrix << 1.0 / scale, 0, -left / scale,
                        0, 1.0 / scale, -top / scale,
                        0, 0, 1;

    //Add border
    cv::copyMakeBorder(
        resized_img, output_img, top, bottom, left, right, cv::BORDER_CONSTANT,
        cv::Scalar(114, 114, 114));

}
/**
 * @brief Generate grids and stride.
 * @param target_w Width of input.
 * @param target_h Height of input.
 * @param strides A vector of stride.
 * @param grid_strides Grid stride generated in this function.
 */

 static void generate_grids_and_stride(
    const int target_w, const int target_h, std::vector<int> & strides,
    std::vector<GridAndStride> & grid_strides)
    {
        for(auto stride : strides){
          int num_grid_w = target_w / stride;
          int num_grid_h = target_h / stride;
          
          for(int g1 = 0; g1 < num_grid_h; g1++){
            for(int g0 = 0; g0 < num_grid_w; g0++){
                grid_strides.emplace_back(GridAndStride{g0, g1, stride});
            }
          }
        }
    }

static void generate_proposals(
    std::vector<ArmorObject> & output_objs, std::vector<float> & scores,
    std::vector<cv::Rect> & rects, const cv::Mat & output_buffer,
    const Eigen::Matrix<float, 3, 3> & transform_matrix, float conf_threshold,
    std::vector<GridAndStride> & grid_strides)
{
    (void)grid_strides;
    constexpr int kConfidenceIndex = 8;
    constexpr int kColorStart = 9;
    constexpr int kNumberStart = kColorStart + NUM_COLORS;
    constexpr int kExpectedOutputCols = kNumberStart + NUM_CLASSES;

    if (output_buffer.cols < kExpectedOutputCols) {
        return;
    }

    for(int anchor_idx = 0; anchor_idx < output_buffer.rows; anchor_idx++){
        //优化边界检测，将at方法换成ptr,从9次边界检测到一次，只检测行的
        const float * output_ptr = output_buffer.ptr<float>(anchor_idx);
        float confidence = sigmoid(output_ptr[kConfidenceIndex]);
        if(confidence < conf_threshold){
            continue;
        }
    
    double color_score, num_score;
    cv::Point color_id, num_id;
    cv::Mat color_scores = output_buffer.row(anchor_idx).colRange(kColorStart, kColorStart + NUM_COLORS);
    cv::Mat num_scores = 
        output_buffer.row(anchor_idx).colRange(kNumberStart, kNumberStart + NUM_CLASSES);
    
    //Argmax
    cv::minMaxLoc(color_scores, nullptr, &color_score, nullptr, &color_id);
    cv::minMaxLoc(num_scores, nullptr, &num_score, nullptr, &num_id);

    float x_1 = output_ptr[0];
    float y_1 = output_ptr[1];
    float x_2 = output_ptr[2];
    float y_2 = output_ptr[3];
    float x_3 = output_ptr[4];
    float y_3 = output_ptr[5];
    float x_4 = output_ptr[6];
    float y_4 = output_ptr[7];

    Eigen::Matrix<float, 3, 4> apex_norm;
    Eigen::Matrix<float, 3, 4> apex_dst;
    //构建齐次矩阵
    apex_norm << x_1, x_2, x_3, x_4,
                y_1, y_2, y_3, y_4,
                1,   1,   1,   1;

    apex_dst = transform_matrix * apex_norm;

    ArmorObject obj;

    obj.pts.resize(4);

    obj.pts[0] = cv::Point2f(apex_dst(0, 0), apex_dst(1, 0));
    obj.pts[1] = cv::Point2f(apex_dst(0, 1), apex_dst(1, 1));
    obj.pts[2] = cv::Point2f(apex_dst(0, 2), apex_dst(1, 2));
    obj.pts[3] = cv::Point2f(apex_dst(0, 3), apex_dst(1, 3));

    auto rect = cv::boundingRect(obj.pts);

    obj.rect = rect;
    //标定时是否是与我定义的枚举类一致
    obj.color = decode_color(color_id.x);
    obj.number = static_cast<ArmorNumber>(num_id.x);
    obj.prob = confidence;
    obj.num_conf = static_cast<float>(num_score);
    obj.color_conf = static_cast<float>(color_score);
    
    rects.push_back(rect);
    scores.push_back(static_cast<float>(num_score));
    output_objs.push_back(std::move(obj));

}
}

/**
 * @brief Calculate intersection area between two objects.
 * @param a Object a.
 * @param b Object b.
 * @return Area of intersection.
 */
[[maybe_unused]] static inline float intersection_area(const ArmorObject & a, const ArmorObject & b)
{
    cv::Rect2f inter = a.rect & b.rect;
    return inter.area();
}

[[maybe_unused]] static void nms_merge_sorted_boxes(
    std::vector<ArmorObject> & faceobjects, std::vector<int> & indices, float nms_threshold)
{
    indices.clear();

    const int n = faceobjects.size();

    std::vector<float> areas(n);
    for(int i = 0; i < n; i++){
        areas[i] = faceobjects[i].rect.area();
    }

    for(int i = 0; i < n; i++){
        ArmorObject & a = faceobjects[i];
        int keep = 1;
        for(size_t j = 0; j < indices.size();j++){
            ArmorObject & b = faceobjects[indices[j]];
            //intersection over union
            float inter_area = intersection_area(a, b);
            float union_area = areas[i] + areas[indices[j]] - inter_area;
            float iou = inter_area / union_area;
            if(iou > nms_threshold || isnan(iou)){
                keep = 0;
                //Stored for Merge
                if(
                    a.number == b.number && iou > MERGE_MIN_IOU &&
                    abs(a.prob - b.prob) < MERGE_CONF_ERROR){
                        for(int i = 0; i < 4; i++){
                            b.pts.push_back(a.pts[i]);
                        }
                    }
            }
        }
        if(keep){
            indices.push_back(i);
        }
    }

}

DetectorOpenVino::DetectorOpenVino(
  const std::filesystem::path & model_path, const std::string & device_name, float conf_threshold,
  int top_k, float nms_threshold, bool auto_init)
:model_path_(model_path),
  device_name_(device_name),
  conf_threshold_(conf_threshold),
  top_k_(top_k),
  nms_threshold_(nms_threshold)
{
    ov_core_ = std::make_unique<ov::Core>();
    if(auto_init){
        init();
    }
    resized_img_.create(INPUT_H, INPUT_W, CV_8UC3);
}

//初始推理引擎
void DetectorOpenVino::init()
{
    if(ov_core_ == nullptr){
        ov_core_ = std::make_unique<ov::Core>();
    }
    auto model = ov_core_->read_model(model_path_);
    //Set infer type
    
    ov::preprocess::PrePostProcessor ppp(model);
    
    ppp.input().tensor()
        .set_element_type(ov::element::u8)
        .set_layout("NHWC")
        .set_color_format(ov::preprocess::ColorFormat::BGR);
    ppp.input().preprocess()
        .convert_element_type(ov::element::f32)
        .convert_color(ov::preprocess::ColorFormat::RGB)
        .scale({255.f, 255.f, 255.f});
    ppp.input().model().set_layout("NCHW");
    ppp.output().tensor().set_element_type(ov::element::f32);
    model = ppp.build();

    //Compile model
    complied_model_ = std::make_unique<ov::CompiledModel>(ov_core_->compile_model(
        model, device_name_, ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY),
            ov::hint::inference_precision(ov::element::f16)));
    strides_ = {8, 16, 32};
    generate_grids_and_stride(INPUT_W, INPUT_H, strides_, grid_strides_);

    infer_request_ = complied_model_->create_infer_request();

    // 启动推理线程
    stop_flag_ = false;
    infer_thread_ = std::thread(&DetectorOpenVino::inferenceLoop, this);
}

DetectorOpenVino::~DetectorOpenVino()
{
    stop();
}

void DetectorOpenVino::stop()
{
    stop_flag_ = true;
    input_cv_.notify_one();
    if (infer_thread_.joinable()) {
        infer_thread_.join();
    }
}


void DetectorOpenVino::pushInput(const cv::Mat & rgb_img, int64_t timestamp_nanosec, int64_t receive_time_nanosec)
{
    if(rgb_img.empty()){
        return;
    }

    // 双缓冲swap模式：copyTo复用push_buffer_内存（同尺寸时零分配），
    // 锁内只做swap（O(1)指针交换）。经过~3帧暖机后，3个Mat循环复用，零malloc/free。
    rgb_img.copyTo(push_buffer_);
    {
        std::lock_guard<std::mutex> lock(input_mutex_);
        cv::swap(push_buffer_, latest_input_.img);
        latest_input_.timestamp_nanosec = timestamp_nanosec;
        latest_input_.receive_time_nanosec = receive_time_nanosec;
        has_new_input_ = true;
        input_cv_.notify_one();
    }
    // swap后push_buffer_持有latest_input_的旧Mat：
    //   - 若推理线程已取走 → push_buffer_为空，下次copyTo会重新分配（仅暖机期）
    //   - 若帧被覆盖（丢帧）→ push_buffer_拿到旧帧的内存，下次copyTo直接复用！
}

void DetectorOpenVino::setCallback(DetectorCallback callback){infer_callback_ = callback;}

void DetectorOpenVino::inferenceLoop()
{
    cv::Mat infer_buffer;

    while (!stop_flag_) {
        int64_t ts, rts;
        {
            std::unique_lock<std::mutex> lock(input_mutex_);
            input_cv_.wait(lock, [this]() { return has_new_input_ || stop_flag_; });
            if (stop_flag_) break;
            cv::swap(infer_buffer, latest_input_.img);
            ts = latest_input_.timestamp_nanosec;
            rts = latest_input_.receive_time_nanosec;
            has_new_input_ = false;
        }

        try {
            processFrame(infer_buffer, ts, rts);
        } catch (const std::exception & e) {
            std::cerr << "[OpenVINO] inference loop error: " << e.what() << std::endl;
            if (stop_flag_) break;
        }
    }
}

void DetectorOpenVino::processFrame(
    const cv::Mat & rgb_img, int64_t timestamp_nanosec, int64_t receive_time_nanosec)
{
    cv::resize(rgb_img, resized_img_, cv::Size(INPUT_W, INPUT_H));
    Eigen::Matrix3f transform_matrix;
    transform_matrix << static_cast<float>(rgb_img.cols) / INPUT_W, 0.0f, 0.0f,
                        0.0f, static_cast<float>(rgb_img.rows) / INPUT_H, 0.0f,
                        0.0f, 0.0f, 1.0f;
    resized_img_.copyTo(blob_);

    auto input_port = complied_model_->input();
    ov::Tensor input_tensor(
        input_port.get_element_type(), ov::Shape(std::vector<size_t>{1, INPUT_H, INPUT_W, 3}),
        blob_.data);
    infer_request_.set_input_tensor(input_tensor);

    auto t_infer_start = std::chrono::high_resolution_clock::now();
    infer_request_.infer();
    auto t_infer_end = std::chrono::high_resolution_clock::now();

    auto output = infer_request_.get_output_tensor();
    auto output_shape = output.get_shape();
    cv::Mat output_buffer(output_shape[1], output_shape[2], CV_32F, output.data());

    std::vector<ArmorObject> objs_tmp, objs_result;
    std::vector<cv::Rect> rects;
    std::vector<float> scores;
    std::vector<int> indices;

    generate_proposals(
        objs_tmp, scores, rects, output_buffer, transform_matrix, this->conf_threshold_,
        this->grid_strides_);

    cv::dnn::NMSBoxes(rects, scores, this->conf_threshold_, this->nms_threshold_, indices, 1.0f, this->top_k_);

    for (size_t i = 0; i < indices.size(); i++) {
        objs_result.push_back(std::move(objs_tmp[indices[i]]));

        if (objs_result[i].pts.size() >= 8) {
            auto n = objs_result[i].pts.size();
            cv::Point2f pts_final[4];

            for (size_t j = 0; j < n; j++) {
                pts_final[j % 4] += objs_result[i].pts[j];
            }

            objs_result[i].pts.resize(4);
            for (int j = 0; j < 4; j++) {
                pts_final[j].x /= static_cast<float>(n) / 4.0;
                pts_final[j].y /= static_cast<float>(n) / 4.0;
                objs_result[i].pts[j] = pts_final[j];
            }
        }
    }

    if (this->infer_callback_) {
        static int frame_count = 0;
        if (++frame_count % 100 == 0) {
            auto t_post_end = std::chrono::high_resolution_clock::now();
            double infer_ms = std::chrono::duration<double, std::milli>(
                t_infer_end - t_infer_start).count();
            double post_ms = std::chrono::duration<double, std::milli>(
                t_post_end - t_infer_end).count();
            std::cout << "[OpenVINO] Infer: " << infer_ms
                      << "ms, Post-Process: " << post_ms << "ms" << std::endl;
        }
        this->infer_callback_(objs_result, timestamp_nanosec, rgb_img, receive_time_nanosec);
    }
}
}  // namespace rm_auto_aim
