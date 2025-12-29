#include "yolov8_trt.h"
#include <opencv2/cudaimgproc.hpp>
#include <boost/algorithm/clamp.hpp>


YoloV8::YoloV8(const std::string &onnxModelPath, const YoloV8Config &config)
    : PROBABILITY_THRESHOLD(config.probabilityThreshold), NMS_THRESHOLD(config.nmsThreshold), TOP_K(config.topK),
      SEG_CHANNELS(config.segChannels), SEG_H(config.segH), SEG_W(config.segW), SEGMENTATION_THRESHOLD(config.segmentationThreshold),
      CLASS_NAMES(config.classNames), NUM_KPS(config.numKPS), KPS_THRESHOLD(config.kpsThreshold) {
    // Specify options for GPU inference
    Options options;
    options.optBatchSize = 1;
    options.maxBatchSize = 1;

    options.precision = config.precision;
    options.calibrationDataDirectoryPath = config.calibrationDataDirectory;

    if (options.precision == Precision::INT8) {
        if (options.calibrationDataDirectoryPath.empty()) {
            throw std::runtime_error("Error: Must supply calibration data path for INT8 calibration");
        }
    }

    // Create our TensorRT inference engine
    m_trtEngine = std::make_unique<Engine<float>>(options);

    // Build the onnx model into a TensorRT engine file, cache the file to disk, and then load the TensorRT engine file into memory.
    // If the engine file already exists on disk, this function will not rebuild but only load into memory.
    // The engine file is rebuilt any time the above Options are changed.
    auto succ = m_trtEngine->buildLoadNetwork(onnxModelPath, SUB_VALS, DIV_VALS, NORMALIZE);
    if (!succ) {
        const std::string errMsg = "Error: Unable to build or load the TensorRT engine. "
                                   "Try increasing TensorRT log severity to kVERBOSE (in /libs/tensorrt-cpp-api/engine.cpp).";
        throw std::runtime_error(errMsg);
    }
}

std::vector<std::vector<cv::cuda::GpuMat>> YoloV8::preprocess(const cv::cuda::GpuMat &gpuImg) {
    // Populate the input vectors
    const auto &inputDims = m_trtEngine->getInputDims();

    // Convert the image from BGR to RGB
    cv::cuda::GpuMat rgbMat;
    cv::cuda::cvtColor(gpuImg, rgbMat, cv::COLOR_BGR2RGB);

    auto resized = rgbMat;

    // Resize to the model expected input size while maintaining the aspect ratio with the use of padding
    if (resized.rows != inputDims[0].d[1] || resized.cols != inputDims[0].d[2]) {
        // Only resize if not already the right size to avoid unecessary copy
        resized = Engine<float>::resizeKeepAspectRatioPadRightBottom(rgbMat, inputDims[0].d[1], inputDims[0].d[2]);
    }

    // Convert to format expected by our inference engine
    // The reason for the strange format is because it supports models with multiple inputs as well as batching
    // In our case though, the model only has a single input and we are using a batch size of 1.
    std::vector<cv::cuda::GpuMat> input{std::move(resized)};
    std::vector<std::vector<cv::cuda::GpuMat>> inputs{std::move(input)};

    // These params will be used in the post-processing stage
    m_imgHeight = rgbMat.rows;
    m_imgWidth = rgbMat.cols;
    m_ratio = 1.f / std::min(inputDims[0].d[2] / static_cast<float>(rgbMat.cols), inputDims[0].d[1] / static_cast<float>(rgbMat.rows));

    return inputs;
}

std::vector<Object> YoloV8::detectObjects(const cv::cuda::GpuMat &inputImageBGR) {
    // Preprocess the input image
#ifdef ENABLE_BENCHMARKS
    static int numIts = 1;
    preciseStopwatch s1;
#endif
    const auto input = preprocess(inputImageBGR);
#ifdef ENABLE_BENCHMARKS
    static long long t1 = 0;
    t1 += s1.elapsedTime<long long, std::chrono::microseconds>();
    preprocess_time = s1.elapsedTime<long long, std::chrono::microseconds>();
    // std::cout << "Avg Preprocess time: " << (t1 / numIts) / 1000.f << " ms" << std::endl;
    // std::cout << "Preprocess time: " << preprocess_time / 1000.f << " ms" << std::endl;
#endif
    // Run inference using the TensorRT engine
#ifdef ENABLE_BENCHMARKS
    preciseStopwatch s2;
#endif
    std::vector<std::vector<std::vector<float>>> featureVectors;
    auto succ = m_trtEngine->runInference(input, featureVectors);
    if (!succ) {
        throw std::runtime_error("Error: Unable to run inference.");
    }
#ifdef ENABLE_BENCHMARKS
    static long long t2 = 0;
    t2 += s2.elapsedTime<long long, std::chrono::microseconds>();
    inference_time = s2.elapsedTime<long long, std::chrono::microseconds>();
    // std::cout << "Avg Inference time: " << (t2 / numIts) / 1000.f << " ms" << std::endl;
    // std::cout << "Inference time: " << inference_time / 1000.f << " ms" << std::endl;
    preciseStopwatch s3;
#endif
    // Check if our model does only object detection or also supports segmentation
    std::vector<Object> ret;
    const auto &numOutputs = m_trtEngine->getOutputDims().size();
    if (numOutputs == 1) {
        // Object detection or pose estimation
        // Since we have a batch size of 1 and only 1 output, we must convert the output from a 3D array to a 1D array.
        std::vector<float> featureVector;
        Engine<float>::transformOutput(featureVectors, featureVector);

        const auto &outputDims = m_trtEngine->getOutputDims();
        int numChannels = outputDims[outputDims.size() - 1].d[1];
        // TODO: Need to improve this to make it more generic (don't use magic number).
        // For now it works with Ultralytics pretrained models.
        
        // if (numChannels == 56) {
        //     // Pose estimation
        //     ret = postprocessPose(featureVector);
        // } else {
            // Object detection
        ret = postprocessDetect(featureVector);
        // }
    } else {
        // Segmentation
        // Since we have a batch size of 1 and 2 outputs, we must convert the output from a 3D array to a 2D array.
        std::vector<std::vector<float>> featureVector;
        Engine<float>::transformOutput(featureVectors, featureVector);
        ret = postProcessSegmentation(featureVector);
    }
#ifdef ENABLE_BENCHMARKS
    static long long t3 = 0;
    t3 += s3.elapsedTime<long long, std::chrono::microseconds>();
    postprocess_time = s3.elapsedTime<long long, std::chrono::microseconds>();
    // std::cout << "Avg Postprocess time: " << (t3 / numIts++) / 1000.f << " ms\n" << std::endl;
    // std::cout << "Postprocess time: " << postprocess_time / 1000.f << " ms\n" << std::endl;
#endif
    return ret;
}

std::vector<Object> YoloV8::detectObjects(const cv::Mat &inputImageBGR, long long &p_inference_time, long long &p_preprocesstime, long long &p_postprocesstime) {
    // Upload the image to GPU memory
    cv::cuda::GpuMat gpuImg;
    gpuImg.upload(inputImageBGR);

    std::vector<Object> objs = detectObjects(gpuImg);

    p_inference_time = inference_time;
    p_preprocesstime = preprocess_time;
    p_postprocesstime = postprocess_time;
    
    // Call detectObjects with the GPU image
    return objs;
}

// std::vector<Object> YoloV8::detectObjects_new(const cv::Mat &inputImageBGR,
//                                               long long &p_inference_time,
//                                               long long &p_preprocesstime,
//                                               long long &p_postprocesstime)
// {
//     const int TILE_ROWS = 2;
//     const int TILE_COLS = 4;
//     const float OVERLAP_RATIO = 0.1f; // 10% overlap

//     auto start_total = std::chrono::high_resolution_clock::now();

//     // --- Step 1: Compute tiles with overlap ---
//     int tileW = inputImageBGR.cols / TILE_COLS;
//     int tileH = inputImageBGR.rows / TILE_ROWS;
//     int overlapW = static_cast<int>(tileW * OVERLAP_RATIO);
//     int overlapH = static_cast<int>(tileH * OVERLAP_RATIO);

//     std::vector<cv::Rect> rois;
//     for (int r = 0; r < TILE_ROWS; ++r) {
//         for (int c = 0; c < TILE_COLS; ++c) {
//             int x0 = std::max(0, c * tileW - overlapW);
//             int y0 = std::max(0, r * tileH - overlapH);
//             int x1 = std::min(inputImageBGR.cols, (c + 1) * tileW + overlapW);
//             int y1 = std::min(inputImageBGR.rows, (r + 1) * tileH + overlapH);
//             rois.emplace_back(x0, y0, x1 - x0, y1 - y0);
//         }
//     }

//     // --- Step 2: Inference sequentially per tile (thread-safe) ---
//     std::vector<std::vector<Object>> allTileDetections;
//     for (auto &roi : rois) {
//         cv::Mat tile = inputImageBGR(roi);
//         if (tile.empty()) continue;

//         cv::cuda::GpuMat gpuTile;
//         gpuTile.upload(tile);
//         auto dets = this->detectObjects(gpuTile);

//         // Translate detections into full-image coordinates
//         for (auto &d : dets) {
//             d.rect.x += roi.x;
//             d.rect.y += roi.y;
//         }

//         // Define "valid" core area (non-overlapped region)
//         cv::Rect validZone(
//             roi.x + overlapW,
//             roi.y + overlapH,
//             roi.width - 2 * overlapW,
//             roi.height - 2 * overlapH);

//         // Keep only detections whose center is inside validZone
//         std::vector<Object> filtered;
//         for (auto &d : dets) {
//             cv::Point2f center(d.rect.x + d.rect.width / 2,
//                                d.rect.y + d.rect.height / 2);
//             // Edge tiles keep all detections
//             bool edge =
//                 roi.x == 0 || roi.y == 0 ||
//                 (roi.x + roi.width) >= inputImageBGR.cols ||
//                 (roi.y + roi.height) >= inputImageBGR.rows;

//             if (edge || validZone.contains(center))
//                 filtered.push_back(d);
//         }

//         allTileDetections.push_back(filtered);
//     }

//     auto end_infer = std::chrono::high_resolution_clock::now();

//     // --- Step 3: Merge detections from all tiles ---
//     std::vector<Object> merged;
//     for (auto &tileSet : allTileDetections)
//         merged.insert(merged.end(), tileSet.begin(), tileSet.end());

//     // --- Step 4: Global Non-Maximum Suppression ---
//     auto nonMaximumSuppression = [](std::vector<Object>& detections, float iouThresh = 0.5f) {
//         std::sort(detections.begin(), detections.end(),
//                   [](const Object& a, const Object& b) { return a.probability > b.probability; });

//         std::vector<Object> result;
//         std::vector<bool> removed(detections.size(), false);

//         for (size_t i = 0; i < detections.size(); ++i) {
//             if (removed[i]) continue;
//             if (detections[i].rect.width < 1.f || detections[i].rect.height < 1.f)
//                 continue;

//             result.push_back(detections[i]);
//             const auto &a = detections[i].rect;

//             for (size_t j = i + 1; j < detections.size(); ++j) {
//                 if (removed[j]) continue;
//                 const auto &b = detections[j].rect;

//                 float inter = (a & b).area();
//                 float uni = a.area() + b.area() - inter;
//                 if (uni <= 1e-6f) continue;

//                 float iou = inter / uni;
//                 if (iou > iouThresh && detections[i].label == detections[j].label)
//                     removed[j] = true;
//             }
//         }
//         return result;
//     };

//     std::vector<Object> finalDetections = nonMaximumSuppression(merged, 0.5f);

//     auto end_total = std::chrono::high_resolution_clock::now();

//     // --- Step 5: Record timing ---
//     p_inference_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_infer - start_total).count();
//     p_preprocesstime = 0;
//     p_postprocesstime = std::chrono::duration_cast<std::chrono::milliseconds>(end_total - end_infer).count();

//     return finalDetections;
// }


std::vector<Object> YoloV8::detectObjects_new(const cv::Mat &inputImageBGR,
                                              long long &p_inference_time,
                                              long long &p_preprocesstime,
                                              long long &p_postprocesstime)
                                            //   bool debugVisualization /* = false */)
{
    const int TILE_ROWS = 2;
    const int TILE_COLS = 4;
    const float OVERLAP_RATIO = 0.8f; // increased overlap

    auto start_total = std::chrono::high_resolution_clock::now();

    // --- Step 1: Compute tiles with overlap ---
    int tileW = inputImageBGR.cols / TILE_COLS;
    int tileH = inputImageBGR.rows / TILE_ROWS;
    int overlapW = static_cast<int>(tileW * OVERLAP_RATIO);
    int overlapH = static_cast<int>(tileH * OVERLAP_RATIO);

    std::vector<cv::Rect> rois;
    for (int r = 0; r < TILE_ROWS; ++r) {
        for (int c = 0; c < TILE_COLS; ++c) {
            int x0 = std::max(0, c * tileW - overlapW);
            int y0 = std::max(0, r * tileH - overlapH);
            int x1 = std::min(inputImageBGR.cols, (c + 1) * tileW + overlapW);
            int y1 = std::min(inputImageBGR.rows, (r + 1) * tileH + overlapH);
            rois.emplace_back(x0, y0, x1 - x0, y1 - y0);
        }
    }

    // --- Step 2: Process each tile ---
    std::vector<std::vector<Object>> allTileDetections;
    for (auto &roi : rois) {
        cv::Mat tile = inputImageBGR(roi);
        if (tile.empty()) continue;

        cv::cuda::GpuMat gpuTile;
        gpuTile.upload(tile);
        auto dets = this->detectObjects(gpuTile);

        // Translate detections into full-image coordinates
        for (auto &d : dets) {
            d.rect.x += roi.x;
            d.rect.y += roi.y;
        }

        // --- Define valid (non-overlap) zone ---
        cv::Rect2f validZone(
            static_cast<float>(roi.x + overlapW),
            static_cast<float>(roi.y + overlapH),
            static_cast<float>(roi.width - 2 * overlapW),
            static_cast<float>(roi.height - 2 * overlapH));

        // Clamp to image bounds
        cv::Rect2f imageBounds(0.f, 0.f,
                               static_cast<float>(inputImageBGR.cols),
                               static_cast<float>(inputImageBGR.rows));
        validZone = validZone & imageBounds;

        std::vector<Object> filtered;
        for (auto &d : dets) {
            cv::Rect2f r = d.rect & imageBounds;
            bool edge =
                roi.x == 0 || roi.y == 0 ||
                (roi.x + roi.width) >= inputImageBGR.cols ||
                (roi.y + roi.height) >= inputImageBGR.rows;

            // keep if overlaps valid zone OR tile is at image edge
            cv::Rect2f intersection(
                std::max(r.x, validZone.x),
                std::max(r.y, validZone.y),
                std::min(r.x + r.width, validZone.x + validZone.width) - std::max(r.x, validZone.x),
                std::min(r.y + r.height, validZone.y + validZone.height) - std::max(r.y, validZone.y));

            if (edge || (intersection.width > 0 && intersection.height > 0))
                filtered.push_back(d);
        }

        allTileDetections.push_back(filtered);
    }

    auto end_infer = std::chrono::high_resolution_clock::now();

    // --- Step 3: Merge ---
    std::vector<Object> merged;
    for (auto &tileSet : allTileDetections)
        merged.insert(merged.end(), tileSet.begin(), tileSet.end());

    // --- Step 4: NMS ---
    auto nonMaximumSuppression = [](std::vector<Object> &detections, float iouThresh = 0.5f) {
        std::sort(detections.begin(), detections.end(),
                  [](const Object &a, const Object &b) { return a.probability > b.probability; });

        std::vector<Object> result;
        std::vector<bool> removed(detections.size(), false);

        for (size_t i = 0; i < detections.size(); ++i) {
            if (removed[i]) continue;
            if (detections[i].rect.width < 1 || detections[i].rect.height < 1) continue;

            result.push_back(detections[i]);
            const auto &a = detections[i].rect;

            for (size_t j = i + 1; j < detections.size(); ++j) {
                if (removed[j]) continue;
                const auto &b = detections[j].rect;

                float inter = (a & b).area();
                float uni = a.area() + b.area() - inter;
                if (uni <= 1e-6f) continue;

                float iou = inter / uni;
                if (iou > iouThresh && detections[i].label == detections[j].label)
                    removed[j] = true;
            }
        }
        return result;
    };

    std::vector<Object> finalDetections = nonMaximumSuppression(merged, 0.45f);

    auto end_total = std::chrono::high_resolution_clock::now();

    p_inference_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_infer - start_total).count();
    p_preprocesstime = 0;
    p_postprocesstime = std::chrono::duration_cast<std::chrono::milliseconds>(end_total - end_infer).count();

    // --- Step 5: Debug Visualization ---
    // if (debugVisualization) {
    //     cv::Mat vis = inputImageBGR.clone();
    //     for (size_t t = 0; t < allTileDetections.size(); ++t) {
    //         cv::Scalar color((t * 53) % 255, (255 - t * 97) % 255, (t * 73) % 255);
    //         for (auto &d : allTileDetections[t]) {
    //             cv::rectangle(vis, d.rect, color, 2);
    //             cv::Point textPos(static_cast<int>(d.rect.x) + 2,
    //                               static_cast<int>(d.rect.y) + 15);
    //             cv::putText(vis, std::to_string(d.label), textPos,
    //                         cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
    //         }
    //     }
    //     cv::imshow("Tile Detections (debug)", vis);
    //     cv::waitKey(1);
    // }

    return finalDetections;
}




// std::vector<Object> YoloV8::detectObjects_new(const cv::Mat &inputImageBGR,
//                                           long long &p_inference_time,
//                                           long long &p_preprocesstime,
//                                           long long &p_postprocesstime) {
//     const int TILE_ROWS = 2;
//     const int TILE_COLS = 4;

//     auto start_total = std::chrono::high_resolution_clock::now();

//     // --- Step 1: Split image into tiles ---
//     std::vector<cv::Rect> rois;
//     int tileW = inputImageBGR.cols / TILE_COLS;
//     int tileH = inputImageBGR.rows / TILE_ROWS;

//     for (int r = 0; r < TILE_ROWS; ++r)
//         for (int c = 0; c < TILE_COLS; ++c)
//             rois.emplace_back(c * tileW, r * tileH, tileW, tileH);

//     // --- Step 2: Run detection in parallel for each tile ---
//     // std::vector<std::future<std::vector<Object>>> futures;
//     // for (auto& roi : rois) {
//     //     cv::Mat tile = inputImageBGR(roi);
//     //     futures.push_back(std::async(std::launch::async, [this, tile]() {
//     //         cv::cuda::GpuMat gpuTile;
//     //         gpuTile.upload(tile);
//     //         return this->detectObjects(gpuTile);  // existing GPU inference function
//     //     }));
//     // }

//     // std::vector<std::vector<Object>> allTileDetections;
//     // for (auto& f : futures)
//     //     allTileDetections.push_back(f.get());

//     std::vector<std::vector<Object>> allTileDetections;
//     for (auto &roi : rois) {
//         cv::Mat tile = inputImageBGR(roi);
//         cv::cuda::GpuMat gpuTile;
//         gpuTile.upload(tile);
//         auto dets = this->detectObjects(gpuTile);
//         allTileDetections.push_back(dets);
//     }

//     auto end_infer = std::chrono::high_resolution_clock::now();

//     // --- Step 3: Merge all detections (shift to global coordinates) ---
//     std::vector<Object> merged;
//     for (size_t i = 0; i < allTileDetections.size(); ++i) {
//         for (auto d : allTileDetections[i]) {
//             d.rect.x += rois[i].x;
//             d.rect.y += rois[i].y;
//             merged.push_back(d);
//         }
//     }

//     // --- Step 4: Apply global Non-Maximum Suppression ---
//     auto nonMaximumSuppression = [](std::vector<Object>& detections, float iouThresh = 0.5f) {
//         std::sort(detections.begin(), detections.end(),
//                   [](const Object& a, const Object& b) { return a.probability > b.probability; });
//         std::vector<Object> result;
//         std::vector<bool> removed(detections.size(), false);

//         for (size_t i = 0; i < detections.size(); ++i) {
//             if (removed[i]) continue;
//             result.push_back(detections[i]);
//             const auto& a = detections[i].rect;

//             for (size_t j = i + 1; j < detections.size(); ++j) {
//                 if (removed[j]) continue;
//                 const auto& b = detections[j].rect;

//                 float inter = (a & b).area();
//                 float uni = a.area() + b.area() - inter;
//                 if (uni <= 1e-6f) continue;  // skip invalid / zero-area boxes
//                 float iou = inter / uni;

//                 if (iou > iouThresh && detections[i].label == detections[j].label)
//                     removed[j] = true;
//             }
//         }
//         return result;
//     };

//     std::vector<Object> finalDetections = nonMaximumSuppression(merged, 0.5f);

//     auto end_total = std::chrono::high_resolution_clock::now();

//     // --- Step 5: Record timing ---
//     p_inference_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_infer - start_total).count();
//     p_preprocesstime = 0;   // optional, you can track inside detectObjects(gpuMat)
//     p_postprocesstime = std::chrono::duration_cast<std::chrono::milliseconds>(end_total - end_infer).count();

//     return finalDetections;
// }



// std::vector<Object> YoloV8::detectObjects_new(const cv::Mat &inputImageBGR,
//                                               long long &p_inference_time,
//                                               long long &p_preprocesstime,
//                                               long long &p_postprocesstime)
// {
//     const int TILE_ROWS = 2;
//     const int TILE_COLS = 4;
//     const int OVERLAP = 64;  // pixels overlap margin

//     int tileW = inputImageBGR.cols / TILE_COLS;
//     int tileH = inputImageBGR.rows / TILE_ROWS;

//     std::vector<cv::Rect> rois;
//     for (int r = 0; r < TILE_ROWS; ++r) {
//         for (int c = 0; c < TILE_COLS; ++c) {
//             int x0 = std::max(0, c * tileW - OVERLAP);
//             int y0 = std::max(0, r * tileH - OVERLAP);
//             int x1 = std::min(inputImageBGR.cols, (c + 1) * tileW + OVERLAP);
//             int y1 = std::min(inputImageBGR.rows, (r + 1) * tileH + OVERLAP);
//             rois.emplace_back(x0, y0, x1 - x0, y1 - y0);
//         }
//     }

//     std::vector<Object> mergedDetections;

//     for (auto &roi : rois) {
//         cv::Mat tile = inputImageBGR(roi);
//         cv::cuda::GpuMat gpuTile;
//         gpuTile.upload(tile);

//         auto input = preprocess(gpuTile);
//         std::vector<std::vector<std::vector<float>>> featureVectors;
//         if (!m_trtEngine->runInference(input, featureVectors)) {
//             std::cerr << "Tile inference failed\n";
//             continue;
//         }

//         std::vector<float> featureVector;
//         Engine<float>::transformOutput(featureVectors, featureVector);
//         auto detections = postprocessDetect(featureVector);

//         // Compute valid (non-overlapped) core region of this tile
//         cv::Rect validZone(
//             roi.x + OVERLAP,
//             roi.y + OVERLAP,
//             roi.width - 2 * OVERLAP,
//             roi.height - 2 * OVERLAP);

//         // Translate detections to full image space
//         for (auto &d : detections) {
//             d.rect.x += roi.x;
//             d.rect.y += roi.y;

//             // Clamp to full image
//             // d.rect &= cv::Rect(0, 0, inputImageBGR.cols, inputImageBGR.rows);

//             d.rect &= cv::Rect_<float>(0.f, 0.f,
//                            static_cast<float>(inputImageBGR.cols),
//                            static_cast<float>(inputImageBGR.rows));

//             // Only keep detections whose centers lie within valid zone
//             cv::Point2f center(d.rect.x + d.rect.width / 2,
//                                d.rect.y + d.rect.height / 2);

//             // Always keep if tile has no overlap on that side
//             bool leftEdge = roi.x == 0;
//             bool rightEdge = roi.x + roi.width >= inputImageBGR.cols;
//             bool topEdge = roi.y == 0;
//             bool bottomEdge = roi.y + roi.height >= inputImageBGR.rows;

//             if (validZone.contains(center) ||
//                 leftEdge || rightEdge || topEdge || bottomEdge)
//             {
//                 mergedDetections.push_back(d);
//             }
//         }
//     }

//     // --- Global NMS merge ---
//     const float iouThresh = 0.5f;
//     std::sort(mergedDetections.begin(), mergedDetections.end(),
//               [](const Object &a, const Object &b) { return a.probability > b.probability; });

//     std::vector<Object> result;
//     std::vector<bool> suppressed(mergedDetections.size(), false);

//     for (size_t i = 0; i < mergedDetections.size(); ++i) {
//         if (suppressed[i]) continue;
//         const auto &a = mergedDetections[i].rect;
//         result.push_back(mergedDetections[i]);

//         for (size_t j = i + 1; j < mergedDetections.size(); ++j) {
//             if (suppressed[j]) continue;
//             const auto &b = mergedDetections[j].rect;
//             if (mergedDetections[i].label != mergedDetections[j].label)
//                 continue;

//             float inter = (a & b).area();
//             float uni = a.area() + b.area() - inter;
//             float iou = inter / uni;
//             if (iou > iouThresh)
//                 suppressed[j] = true;
//         }
//     }

//     return result;
// }


// std::vector<Object> YoloV8::detectObjects_new(const cv::Mat &inputImageBGR,
//                                               long long &p_inference_time,
//                                               long long &p_preprocesstime,
//                                               long long &p_postprocesstime)
// {
//     const int TILE_ROWS = 2;
//     const int TILE_COLS = 4;
//     const int OVERLAP = 64;  // <-- overlap in pixels to avoid cut-off detections

//     int tileW = inputImageBGR.cols / TILE_COLS;
//     int tileH = inputImageBGR.rows / TILE_ROWS;

//     std::vector<cv::Rect> rois;
//     for (int r = 0; r < TILE_ROWS; ++r) {
//         for (int c = 0; c < TILE_COLS; ++c) {
//             int x0 = std::max(0, c * tileW - OVERLAP);
//             int y0 = std::max(0, r * tileH - OVERLAP);
//             int x1 = std::min(inputImageBGR.cols, (c + 1) * tileW + OVERLAP);
//             int y1 = std::min(inputImageBGR.rows, (r + 1) * tileH + OVERLAP);
//             rois.emplace_back(x0, y0, x1 - x0, y1 - y0);
//         }
//     }

//     std::vector<Object> merged;

//     // Sequential inference per tile
//     for (auto &roi : rois) {
//         cv::Mat tile = inputImageBGR(roi);
//         cv::cuda::GpuMat gpuTile;
//         gpuTile.upload(tile);

//         auto input = preprocess(gpuTile);
//         std::vector<std::vector<std::vector<float>>> featureVectors;

//         bool succ = m_trtEngine->runInference(input, featureVectors);
//         if (!succ) {
//             std::cerr << "Tile inference failed\n";
//             continue;
//         }

//         std::vector<float> featureVector;
//         Engine<float>::transformOutput(featureVectors, featureVector);
//         auto detections = postprocessDetect(featureVector);

//         // Translate detections back to full-image coordinates
//         for (auto &d : detections) {
//             d.rect.x += roi.x;
//             d.rect.y += roi.y;

//             // Clamp box to image bounds
//             d.rect.x = std::max(0.f, d.rect.x);
//             d.rect.y = std::max(0.f, d.rect.y);
//             d.rect.width = std::min((float)inputImageBGR.cols - d.rect.x, d.rect.width);
//             d.rect.height = std::min((float)inputImageBGR.rows - d.rect.y, d.rect.height);

//             // Only keep detections well inside ROI (avoid double-counting overlaps)
//             float centerX = d.rect.x + d.rect.width / 2;
//             float centerY = d.rect.y + d.rect.height / 2;
//             if (centerX > roi.x + OVERLAP/2 && centerX < roi.x + roi.width - OVERLAP/2 &&
//                 centerY > roi.y + OVERLAP/2 && centerY < roi.y + roi.height - OVERLAP/2) {
//                 merged.push_back(d);
//             }
//         }
//     }

//     // Apply final global NMS
//     auto nonMaximumSuppression = [](std::vector<Object>& detections, float iouThresh = 0.5f) {
//         std::sort(detections.begin(), detections.end(),
//                   [](const Object& a, const Object& b) { return a.probability > b.probability; });
//         std::vector<Object> result;
//         std::vector<bool> removed(detections.size(), false);

//         for (size_t i = 0; i < detections.size(); ++i) {
//             if (removed[i]) continue;
//             result.push_back(detections[i]);
//             const auto &a = detections[i].rect;
//             for (size_t j = i + 1; j < detections.size(); ++j) {
//                 if (removed[j]) continue;
//                 const auto &b = detections[j].rect;
//                 float inter = (a & b).area();
//                 float uni = a.area() + b.area() - inter;
//                 float iou = inter / uni;
//                 if (iou > iouThresh && detections[i].label == detections[j].label)
//                     removed[j] = true;
//             }
//         }
//         return result;
//     };

//     return nonMaximumSuppression(merged, 0.5f);
// }




// std::vector<Object> YoloV8::detectObjects_new(const cv::Mat &inputImageBGR,
//                                               long long &p_inference_time,
//                                               long long &p_preprocesstime,
//                                               long long &p_postprocesstime)
// {
//     const int TILE_ROWS = 2;
//     const int TILE_COLS = 4;

//     std::vector<cv::Rect> rois;
//     int tileW = inputImageBGR.cols / TILE_COLS;
//     int tileH = inputImageBGR.rows / TILE_ROWS;

//     for (int r = 0; r < TILE_ROWS; ++r)
//         for (int c = 0; c < TILE_COLS; ++c)
//             rois.emplace_back(c * tileW, r * tileH, tileW, tileH);

//     std::vector<std::vector<Object>> allTileDetections;

//     // ✅ Sequential inference — safe to use runInference()
//     for (auto& roi : rois) {
//         cv::Mat tile = inputImageBGR(roi);
//         cv::cuda::GpuMat gpuTile;
//         gpuTile.upload(tile);

//         auto input = preprocess(gpuTile);
//         std::vector<std::vector<std::vector<float>>> featureVectors;

//         // Calls existing, single-thread-safe inference
//         bool succ = m_trtEngine->runInference(input, featureVectors);
//         if (!succ) {
//             std::cerr << "Tile inference failed\n";
//             continue;
//         }

//         std::vector<Object> detections;
//         std::vector<float> featureVector;
//         Engine<float>::transformOutput(featureVectors, featureVector);
//         detections = postprocessDetect(featureVector);

//         allTileDetections.push_back(detections);
//     }

//     // Merge tile detections back to global coordinates
//     std::vector<Object> merged;
//     for (size_t i = 0; i < allTileDetections.size(); ++i) {
//         for (auto d : allTileDetections[i]) {
//             d.rect.x += rois[i].x;
//             d.rect.y += rois[i].y;
//             merged.push_back(d);
//         }
//     }

//     // Apply global NMS
//     auto nonMaximumSuppression = [](std::vector<Object>& detections, float iouThresh = 0.5f) {
//         std::sort(detections.begin(), detections.end(),
//                   [](const Object& a, const Object& b) { return a.probability > b.probability; });
//         std::vector<Object> result;
//         std::vector<bool> removed(detections.size(), false);

//         for (size_t i = 0; i < detections.size(); ++i) {
//             if (removed[i]) continue;
//             result.push_back(detections[i]);
//             const auto& a = detections[i].rect;
//             for (size_t j = i + 1; j < detections.size(); ++j) {
//                 if (removed[j]) continue;
//                 const auto& b = detections[j].rect;
//                 float inter = (a & b).area();
//                 float uni = a.area() + b.area() - inter;
//                 float iou = inter / uni;
//                 if (iou > iouThresh && detections[i].label == detections[j].label)
//                     removed[j] = true;
//             }
//         }
//         return result;
//     };

//     return nonMaximumSuppression(merged, 0.5f);
// }



// std::vector<Object> YoloV8::detectObjects_new(const cv::Mat &inputImageBGR,
//                                           long long &p_inference_time,
//                                           long long &p_preprocesstime,
//                                           long long &p_postprocesstime) {
//     const int TILE_ROWS = 2;
//     const int TILE_COLS = 4;

//     auto start_total = std::chrono::high_resolution_clock::now();

//     // --- Step 1: Split image into tiles ---
//     std::vector<cv::Rect> rois;
//     int tileW = inputImageBGR.cols / TILE_COLS;
//     int tileH = inputImageBGR.rows / TILE_ROWS;

//     for (int r = 0; r < TILE_ROWS; ++r)
//         for (int c = 0; c < TILE_COLS; ++c)
//             rois.emplace_back(c * tileW, r * tileH, tileW, tileH);

//     // --- Step 2: Run detection in parallel for each tile ---
//     std::vector<std::future<std::vector<Object>>> futures;
//     for (auto& roi : rois) {
//         cv::Mat tile = inputImageBGR(roi);
//         futures.push_back(std::async(std::launch::async, [this, tile]() {
//             cv::cuda::GpuMat gpuTile;
//             gpuTile.upload(tile);
//             return this->detectObjects(gpuTile);  // existing GPU inference function
//         }));
//     }

//     std::vector<std::vector<Object>> allTileDetections;
//     for (auto& f : futures)
//         allTileDetections.push_back(f.get());

//     auto end_infer = std::chrono::high_resolution_clock::now();

//     // --- Step 3: Merge all detections (shift to global coordinates) ---
//     std::vector<Object> merged;
//     for (size_t i = 0; i < allTileDetections.size(); ++i) {
//         for (auto d : allTileDetections[i]) {
//             d.rect.x += rois[i].x;
//             d.rect.y += rois[i].y;
//             merged.push_back(d);
//         }
//     }

//     // --- Step 4: Apply global Non-Maximum Suppression ---
//     auto nonMaximumSuppression = [](std::vector<Object>& detections, float iouThresh = 0.5f) {
//         std::sort(detections.begin(), detections.end(),
//                   [](const Object& a, const Object& b) { return a.probability > b.probability; });
//         std::vector<Object> result;
//         std::vector<bool> removed(detections.size(), false);

//         for (size_t i = 0; i < detections.size(); ++i) {
//             if (removed[i]) continue;
//             result.push_back(detections[i]);
//             const auto& a = detections[i].rect;

//             for (size_t j = i + 1; j < detections.size(); ++j) {
//                 if (removed[j]) continue;
//                 const auto& b = detections[j].rect;

//                 float inter = (a & b).area();
//                 float uni = a.area() + b.area() - inter;
//                 float iou = inter / uni;

//                 if (iou > iouThresh && detections[i].label == detections[j].label)
//                     removed[j] = true;
//             }
//         }
//         return result;
//     };

//     std::vector<Object> finalDetections = nonMaximumSuppression(merged, 0.5f);

//     auto end_total = std::chrono::high_resolution_clock::now();

//     // --- Step 5: Record timing ---
//     p_inference_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_infer - start_total).count();
//     p_preprocesstime = 0;   // optional, you can track inside detectObjects(gpuMat)
//     p_postprocesstime = std::chrono::duration_cast<std::chrono::milliseconds>(end_total - end_infer).count();

//     return finalDetections;
// }


// std::vector<Object> YoloV8::detectObjects_new(const cv::Mat &inputImageBGR,
//                                               long long &p_inference_time,
//                                               long long &p_preprocesstime,
//                                               long long &p_postprocesstime)
// {
//     const int TILE_ROWS = 2;
//     const int TILE_COLS = 4;

//     auto start_total = std::chrono::high_resolution_clock::now();

//     // --- Step 1: Split image into tiles ---
//     std::vector<cv::Rect> rois;
//     int tileW = inputImageBGR.cols / TILE_COLS;
//     int tileH = inputImageBGR.rows / TILE_ROWS;

//     for (int r = 0; r < TILE_ROWS; ++r)
//         for (int c = 0; c < TILE_COLS; ++c)
//             rois.emplace_back(c * tileW, r * tileH, tileW, tileH);

//     // --- Step 2: Parallel inference, each thread gets its own context ---
//     std::vector<std::future<std::vector<Object>>> futures;
//     for (auto& roi : rois) {
//         cv::Mat tile = inputImageBGR(roi);

//         futures.push_back(std::async(std::launch::async, [this, tile]() {
//             // ✅ Create a thread-local TensorRT context
//             auto ctx = m_trtEngine->createContext();
//             cudaStream_t stream;
//             cudaStreamCreate(&stream);

//             cv::cuda::GpuMat gpuTile;
//             gpuTile.upload(tile);

//             // Preprocess + inference + postprocess
//             auto input = preprocess(gpuTile);
//             std::vector<std::vector<std::vector<float>>> featureVectors;
//             bool succ = m_trtEngine->runInference_new(input, featureVectors, ctx, stream);
//             if (!succ) {
//                 cudaStreamDestroy(stream);
//                 // ctx->destroy();
//                 delete ctx;
//                 throw std::runtime_error("Tile inference failed.");
//             }

//             cudaStreamSynchronize(stream);

//             std::vector<Object> ret;
//             const auto& numOutputs = m_trtEngine->getOutputDims().size();
//             if (numOutputs == 1) {
//                 std::vector<float> featureVector;
//                 Engine<float>::transformOutput(featureVectors, featureVector);
//                 ret = postprocessDetect(featureVector);
//             } else {
//                 std::vector<std::vector<float>> featureVector;
//                 Engine<float>::transformOutput(featureVectors, featureVector);
//                 ret = postProcessSegmentation(featureVector);
//             }

//             cudaStreamDestroy(stream);
//             // ctx->destroy();
//             delete ctx;

//             return ret;
//         }));
//     }

//     // --- Step 3: Gather results ---
//     std::vector<std::vector<Object>> allTileDetections;
//     for (auto& f : futures)
//         allTileDetections.push_back(f.get());

//     auto end_infer = std::chrono::high_resolution_clock::now();

//     // --- Step 4: Merge to global coordinates ---
//     std::vector<Object> merged;
//     for (size_t i = 0; i < allTileDetections.size(); ++i) {
//         for (auto d : allTileDetections[i]) {
//             d.rect.x += rois[i].x;
//             d.rect.y += rois[i].y;
//             merged.push_back(d);
//         }
//     }

//     // --- Step 5: Global Non-Maximum Suppression ---
//     auto nonMaximumSuppression = [](std::vector<Object>& detections, float iouThresh = 0.5f) {
//         std::sort(detections.begin(), detections.end(),
//                   [](const Object& a, const Object& b) { return a.probability > b.probability; });
//         std::vector<Object> result;
//         std::vector<bool> removed(detections.size(), false);

//         for (size_t i = 0; i < detections.size(); ++i) {
//             if (removed[i]) continue;
//             result.push_back(detections[i]);
//             const auto& a = detections[i].rect;

//             for (size_t j = i + 1; j < detections.size(); ++j) {
//                 if (removed[j]) continue;
//                 const auto& b = detections[j].rect;

//                 float inter = (a & b).area();
//                 float uni = a.area() + b.area() - inter;
//                 float iou = inter / uni;

//                 if (iou > iouThresh && detections[i].label == detections[j].label)
//                     removed[j] = true;
//             }
//         }
//         return result;
//     };

//     std::vector<Object> finalDetections = nonMaximumSuppression(merged, 0.5f);

//     auto end_total = std::chrono::high_resolution_clock::now();
//     p_inference_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_infer - start_total).count();
//     p_preprocesstime = 0;
//     p_postprocesstime = std::chrono::duration_cast<std::chrono::milliseconds>(end_total - end_infer).count();

//     return finalDetections;
// }


std::vector<Object> YoloV8::postProcessSegmentation(std::vector<std::vector<float>> &featureVectors) {
    const auto &outputDims = m_trtEngine->getOutputDims();

    int numChannels = outputDims[0].d[1];
    int numAnchors = outputDims[0].d[2];

    const auto numClasses = numChannels - SEG_CHANNELS - 4;

    // Ensure the output lengths are correct
    if (featureVectors[0].size() != static_cast<size_t>(numChannels) * numAnchors) {
        throw std::logic_error("Output at index 0 has incorrect length");
    }

    if (featureVectors[1].size() != static_cast<size_t>(SEG_CHANNELS) * SEG_H * SEG_W) {
        throw std::logic_error("Output at index 1 has incorrect length");
    }

    cv::Mat output = cv::Mat(numChannels, numAnchors, CV_32F, featureVectors[0].data());
    output = output.t();

    cv::Mat protos = cv::Mat(SEG_CHANNELS, SEG_H * SEG_W, CV_32F, featureVectors[1].data());

    std::vector<int> labels;
    std::vector<float> scores;
    std::vector<cv::Rect> bboxes;
    std::vector<cv::Mat> maskConfs;
    std::vector<int> indices;

    // Object the bounding boxes and class labels
    for (int i = 0; i < numAnchors; i++) {
        auto rowPtr = output.row(i).ptr<float>();
        auto bboxesPtr = rowPtr;
        auto scoresPtr = rowPtr + 4;
        auto maskConfsPtr = rowPtr + 4 + numClasses;
        auto maxSPtr = std::max_element(scoresPtr, scoresPtr + numClasses);
        float score = *maxSPtr;
        if (score > PROBABILITY_THRESHOLD) {
            float x = *bboxesPtr++;
            float y = *bboxesPtr++;
            float w = *bboxesPtr++;
            float h = *bboxesPtr;

            float x0 = boost::algorithm::clamp((x - 0.5f * w) * m_ratio, 0.f, m_imgWidth);
            float y0 = boost::algorithm::clamp((y - 0.5f * h) * m_ratio, 0.f, m_imgHeight);
            float x1 = boost::algorithm::clamp((x + 0.5f * w) * m_ratio, 0.f, m_imgWidth);
            float y1 = boost::algorithm::clamp((y + 0.5f * h) * m_ratio, 0.f, m_imgHeight);

            int label = maxSPtr - scoresPtr;
            cv::Rect_<float> bbox;
            bbox.x = x0;
            bbox.y = y0;
            bbox.width = x1 - x0;
            bbox.height = y1 - y0;

            cv::Mat maskConf = cv::Mat(1, SEG_CHANNELS, CV_32F, maskConfsPtr);

            bboxes.push_back(bbox);
            labels.push_back(label);
            scores.push_back(score);
            maskConfs.push_back(maskConf);
        }
    }

    // Require OpenCV 4.7 for this function
    cv::dnn::NMSBoxesBatched(bboxes, scores, labels, PROBABILITY_THRESHOLD, NMS_THRESHOLD, indices);

    // Obtain the segmentation masks
    cv::Mat masks;
    std::vector<Object> objs;
    int cnt = 0;
    for (auto &i : indices) {
        if (cnt >= TOP_K) {
            break;
        }
        cv::Rect tmp = bboxes[i];
        Object obj;
        obj.label = labels[i];
        obj.rect = tmp;
        obj.probability = scores[i];
        masks.push_back(maskConfs[i]);
        objs.push_back(obj);
        cnt += 1;
    }

    // Convert segmentation mask to original frame
    if (!masks.empty()) {
        cv::Mat matmulRes = (masks * protos).t();
        cv::Mat maskMat = matmulRes.reshape(indices.size(), {SEG_W, SEG_H});

        std::vector<cv::Mat> maskChannels;
        cv::split(maskMat, maskChannels);
        const auto inputDims = m_trtEngine->getInputDims();

        cv::Rect roi;
        if (m_imgHeight > m_imgWidth) {
            roi = cv::Rect(0, 0, SEG_W * m_imgWidth / m_imgHeight, SEG_H);
        } else {
            roi = cv::Rect(0, 0, SEG_W, SEG_H * m_imgHeight / m_imgWidth);
        }

        for (size_t i = 0; i < indices.size(); i++) {
            cv::Mat dest, mask;
            cv::exp(-maskChannels[i], dest);
            dest = 1.0 / (1.0 + dest);
            dest = dest(roi);
            cv::resize(dest, mask, cv::Size(static_cast<int>(m_imgWidth), static_cast<int>(m_imgHeight)), cv::INTER_LINEAR);
            objs[i].boxMask = mask(objs[i].rect) > SEGMENTATION_THRESHOLD;
        }
    }

    return objs;
}

// std::vector<Object> YoloV8::postprocessPose(std::vector<float> &featureVector) {
//     const auto &outputDims = m_trtEngine->getOutputDims();
//     auto numChannels = outputDims[0].d[1];
//     auto numAnchors = outputDims[0].d[2];

//     std::vector<cv::Rect> bboxes;
//     std::vector<float> scores;
//     std::vector<int> labels;
//     std::vector<int> indices;
//     std::vector<std::vector<float>> kpss;

//     cv::Mat output = cv::Mat(numChannels, numAnchors, CV_32F, featureVector.data());
//     output = output.t();

//     // Get all the YOLO proposals
//     for (int i = 0; i < numAnchors; i++) {
//         auto rowPtr = output.row(i).ptr<float>();
//         auto bboxesPtr = rowPtr;
//         auto scoresPtr = rowPtr + 4;
//         auto kps_ptr = rowPtr + 5;
//         float score = *scoresPtr;
//         if (score > PROBABILITY_THRESHOLD) {
//             float x = *bboxesPtr++;
//             float y = *bboxesPtr++;
//             float w = *bboxesPtr++;
//             float h = *bboxesPtr;

//             float x0 = boost::algorithm::clamp((x - 0.5f * w) * m_ratio, 0.f, m_imgWidth);
//             float y0 = boost::algorithm::clamp((y - 0.5f * h) * m_ratio, 0.f, m_imgHeight);
//             float x1 = boost::algorithm::clamp((x + 0.5f * w) * m_ratio, 0.f, m_imgWidth);
//             float y1 = boost::algorithm::clamp((y + 0.5f * h) * m_ratio, 0.f, m_imgHeight);

//             cv::Rect_<float> bbox;
//             bbox.x = x0;
//             bbox.y = y0;
//             bbox.width = x1 - x0;
//             bbox.height = y1 - y0;

//             std::vector<float> kps;
//             for (int k = 0; k < NUM_KPS; k++) {
//                 float kpsX = *(kps_ptr + 3 * k) * m_ratio;
//                 float kpsY = *(kps_ptr + 3 * k + 1) * m_ratio;
//                 float kpsS = *(kps_ptr + 3 * k + 2);
//                 kpsX = boost::algorithm::clamp(kpsX, 0.f, m_imgWidth);
//                 kpsY = boost::algorithm::clamp(kpsY, 0.f, m_imgHeight);
//                 kps.push_back(kpsX);
//                 kps.push_back(kpsY);
//                 kps.push_back(kpsS);
//             }

//             bboxes.push_back(bbox);
//             labels.push_back(0); // All detected objects are people
//             scores.push_back(score);
//             kpss.push_back(kps);
//         }
//     }

//     // Run NMS
//     cv::dnn::NMSBoxesBatched(bboxes, scores, labels, PROBABILITY_THRESHOLD, NMS_THRESHOLD, indices);

//     std::vector<Object> objects;

//     // Choose the top k detections
//     int cnt = 0;
//     for (auto &chosenIdx : indices) {
//         if (cnt >= TOP_K) {
//             break;
//         }

//         Object obj{};
//         obj.probability = scores[chosenIdx];
//         obj.label = labels[chosenIdx];
//         obj.rect = bboxes[chosenIdx];
//         obj.kps = kpss[chosenIdx];
//         objects.push_back(obj);

//         cnt += 1;
//     }

//     return objects;
// }

std::vector<Object> YoloV8::postprocessDetect(std::vector<float> &featureVector) {
    const auto &outputDims = m_trtEngine->getOutputDims();
    auto numChannels = outputDims[0].d[1];
    auto numAnchors = outputDims[0].d[2];

    auto numClasses = CLASS_NAMES.size();

    std::vector<cv::Rect> bboxes;
    std::vector<float> scores;
    std::vector<int> labels;
    std::vector<int> indices;

    cv::Mat output = cv::Mat(numChannels, numAnchors, CV_32F, featureVector.data());
    output = output.t();

    // Get all the YOLO proposals
    for (int i = 0; i < numAnchors; i++) {
        auto rowPtr = output.row(i).ptr<float>();
        auto bboxesPtr = rowPtr;
        auto scoresPtr = rowPtr + 4;
        auto maxSPtr = std::max_element(scoresPtr, scoresPtr + numClasses);
        float score = *maxSPtr;
        if (score > PROBABILITY_THRESHOLD) {
            float x = *bboxesPtr++;
            float y = *bboxesPtr++;
            float w = *bboxesPtr++;
            float h = *bboxesPtr;

            float x0 = boost::algorithm::clamp((x - 0.5f * w) * m_ratio, 0.f, m_imgWidth);
            float y0 = boost::algorithm::clamp((y - 0.5f * h) * m_ratio, 0.f, m_imgHeight);
            float x1 = boost::algorithm::clamp((x + 0.5f * w) * m_ratio, 0.f, m_imgWidth);
            float y1 = boost::algorithm::clamp((y + 0.5f * h) * m_ratio, 0.f, m_imgHeight);

            int label = maxSPtr - scoresPtr;
            cv::Rect_<float> bbox;
            bbox.x = x0;
            bbox.y = y0;
            bbox.width = x1 - x0;
            bbox.height = y1 - y0;

            bboxes.push_back(bbox);
            labels.push_back(label);
            scores.push_back(score);
        }
    }

    // Run NMS
    cv::dnn::NMSBoxesBatched(bboxes, scores, labels, PROBABILITY_THRESHOLD, NMS_THRESHOLD, indices);

    std::vector<Object> objects;

    // Choose the top k detections
    int cnt = 0;
    for (auto &chosenIdx : indices) {
        if (cnt >= TOP_K) {
            break;
        }

        Object obj{};
        obj.probability = scores[chosenIdx];
        obj.label = labels[chosenIdx];
        obj.rect = bboxes[chosenIdx];
        objects.push_back(obj);

        cnt += 1;
    }

    return objects;
}

// void YoloV8::drawObjectLabels(cv::Mat &image, const std::vector<Object> &objects, unsigned int scale) {
//     // If segmentation information is present, start with that
//     if (!objects.empty() && !objects[0].boxMask.empty()) {
//         cv::Mat mask = image.clone();
//         for (const auto &object : objects) {
//             // Choose the color
//             int colorIndex = object.label % COLOR_LIST.size(); // We have only defined 80 unique colors
//             cv::Scalar color = cv::Scalar(COLOR_LIST[colorIndex][0], COLOR_LIST[colorIndex][1], COLOR_LIST[colorIndex][2]);

//             // Add the mask for said object
//             mask(object.rect).setTo(color * 255, object.boxMask);
//         }
//         // Add all the masks to our image
//         cv::addWeighted(image, 0.5, mask, 0.8, 1, image);
//     }

//     // Bounding boxes and annotations
//     for (auto &object : objects) {
//         // Choose the color
//         int colorIndex = object.label % COLOR_LIST.size(); // We have only defined 80 unique colors
//         cv::Scalar color = cv::Scalar(COLOR_LIST[colorIndex][0], COLOR_LIST[colorIndex][1], COLOR_LIST[colorIndex][2]);
//         float meanColor = cv::mean(color)[0];
//         cv::Scalar txtColor;
//         if (meanColor > 0.5) {
//             txtColor = cv::Scalar(0, 0, 0);
//         } else {
//             txtColor = cv::Scalar(255, 255, 255);
//         }

//         const auto &rect = object.rect;

//         // Draw rectangles and text
//         char text[256];
//         sprintf(text, "%s %.1f%%", CLASS_NAMES[object.label].c_str(), object.probability * 100);

//         int baseLine = 0;
//         cv::Size labelSize = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 0.35 * scale, scale, &baseLine);

//         cv::Scalar txt_bk_color = color * 0.7 * 255;

//         int x = object.rect.x;
//         int y = object.rect.y + 1;

//         cv::rectangle(image, rect, color * 255, scale + 1);

//         cv::rectangle(image, cv::Rect(cv::Point(x, y), cv::Size(labelSize.width, labelSize.height + baseLine)), txt_bk_color, -1);

//         cv::putText(image, text, cv::Point(x, y + labelSize.height), cv::FONT_HERSHEY_SIMPLEX, 0.35 * scale, txtColor, scale);

//         // Pose estimation
//         if (!object.kps.empty()) {
//             auto &kps = object.kps;
//             for (int k = 0; k < NUM_KPS + 2; k++) {
//                 if (k < NUM_KPS) {
//                     int kpsX = std::round(kps[k * 3]);
//                     int kpsY = std::round(kps[k * 3 + 1]);
//                     float kpsS = kps[k * 3 + 2];
//                     if (kpsS > KPS_THRESHOLD) {
//                         cv::Scalar kpsColor = cv::Scalar(KPS_COLORS[k][0], KPS_COLORS[k][1], KPS_COLORS[k][2]);
//                         cv::circle(image, {kpsX, kpsY}, 5, kpsColor, -1);
//                     }
//                 }
//                 auto &ske = SKELETON[k];
//                 int pos1X = std::round(kps[(ske[0] - 1) * 3]);
//                 int pos1Y = std::round(kps[(ske[0] - 1) * 3 + 1]);

//                 int pos2X = std::round(kps[(ske[1] - 1) * 3]);
//                 int pos2Y = std::round(kps[(ske[1] - 1) * 3 + 1]);

//                 float pos1S = kps[(ske[0] - 1) * 3 + 2];
//                 float pos2S = kps[(ske[1] - 1) * 3 + 2];

//                 if (pos1S > KPS_THRESHOLD && pos2S > KPS_THRESHOLD) {
//                     cv::Scalar limbColor = cv::Scalar(LIMB_COLORS[k][0], LIMB_COLORS[k][1], LIMB_COLORS[k][2]);
//                     cv::line(image, {pos1X, pos1Y}, {pos2X, pos2Y}, limbColor, 2);
//                 }
//             }
//         }
//     }
// }