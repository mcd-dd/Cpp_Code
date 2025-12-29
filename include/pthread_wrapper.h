#ifndef PTHREAD_WRAPPER_H
#define PTHREAD_WRAPPER_H

#include <pthread.h>
#include <tuple>
#include <utility>

// Helper to invoke member function with tuple unpacking
template <typename T, typename MemFn, typename Tuple, std::size_t... I>
auto invoke_helper(T* obj, MemFn memFn, Tuple&& tup, std::index_sequence<I...>)
    -> decltype((obj->*memFn)(std::get<I>(std::forward<Tuple>(tup))...));

template <typename T, typename MemFn, typename Tuple>
auto invoke(T* obj, MemFn memFn, Tuple&& tup)
    -> decltype(invoke_helper(obj, memFn, std::forward<Tuple>(tup),
                              std::make_index_sequence<std::tuple_size<std::decay_t<Tuple>>::value>{}));

// Container to hold the callable data
template <typename T, typename MemFn, typename... Args>
struct ThreadCall {
    T* obj;
    MemFn memFn;
    std::tuple<Args...> args;

    ThreadCall(T* o, MemFn mf, Args&&... a);
};

// pthread entry point function
template <typename T, typename MemFn, typename... Args>
void* thread_entry(void* arg);

// Starts pthread with member function call
template <typename T, typename MemFn, typename... Args>
int pthread_create_member(pthread_t* thread, T* obj, MemFn memFn, Args&&... args);

#include "../src/pthread_wrapper.tpp"

#endif // PTHREAD_WRAPPER_H
