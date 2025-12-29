#ifndef MESSAGE_QUEUE_H
#define MESSAGE_QUEUE_H

#include <mutex>
#include <deque>
#include <future>
#include <pthread.h>

template <typename T> class MessageQueue
{
public:
    // Constructor
    MessageQueue()
    {
        pthread_mutex_init(&_mtx, nullptr);
        pthread_cond_init(&_cond, nullptr);
    }

    // Destructor
    ~MessageQueue()
    {
        pthread_mutex_destroy(&_mtx);
        pthread_cond_destroy(&_cond);
    }

    // Method to send message (move semantics)
    void send(T &&msg)
    {
        pthread_mutex_lock(&_mtx);
        if (_queue.size() >= 1)
        {
            _queue.pop_front();
            --_size;
        }
        _queue.push_back(std::move(msg));
        ++_size;
        pthread_cond_signal(&_cond); // Notify one waiting thread
        pthread_mutex_unlock(&_mtx);
    }

    // Method to receive message (blocks if queue is empty)
    T receive()
    {
        pthread_mutex_lock(&_mtx);
        while (_queue.empty())
        {
            pthread_cond_wait(&_cond, &_mtx);
        }

        T msg = std::move(_queue.front());
        _queue.pop_front();
        --_size;

        pthread_mutex_unlock(&_mtx);
        return msg;
    }

    // Return true if queue is empty
    bool is_empty()
    {
        pthread_mutex_lock(&_mtx);
        bool empty = _queue.empty();
        pthread_mutex_unlock(&_mtx);
        return empty;
    }

    // Return size of the queue
    int get_size()
    {
        pthread_mutex_lock(&_mtx);
        int size = _size;
        pthread_mutex_unlock(&_mtx);
        return size;
    }

private:
    std::deque<T> _queue;
    pthread_mutex_t _mtx;
    pthread_cond_t _cond;
    int _size{0};
};

#endif
