#include <mutex>
#include <chrono>
#include <thread>
#include <pthread.h>
#include <unistd.h>
#include <mutex>
#include <deque>
#include <future>
using namespace std;
// extern std::mutex framegrabmutex;
extern bool frame_running;
extern int WIDTH_FRAME;
extern int HEIGHT_FRAME;

// extern std::condition_variable _fg_cond;

extern pthread_mutex_t gstreamerframegrabmutex;
extern pthread_cond_t _gstreamer_fg_cond;