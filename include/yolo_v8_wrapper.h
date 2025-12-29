#ifdef __cplusplus
extern "C" {
#endif

void* yolo_create(const char* model_path);              // returns opaque pointer
void yolo_destroy(void* instance);                      // deletes instance
void yolo_detect_image(void* instance, const char* path);  // dummy call

#ifdef __cplusplus
}
#endif