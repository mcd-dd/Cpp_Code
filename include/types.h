#include <iostream>
#include <stdlib.h>
#include <unistd.h>
#include <stdio.h>
#include <gstreamer-1.0/gst/gst.h>
#include <gst/gst.h>
#include <gtk/gtk.h>
#include <gst/base/gstbasesink.h>
#include <gst/app/gstappsrc.h>
#include <gst/app/gstappsink.h>
#include <deque>
using namespace std;
typedef struct _CustomData {
	gboolean is_live;
	GstElement* pipeline;
	GMainLoop* pMain_Loop;
	bool restart_requested = false;
}CustomData;