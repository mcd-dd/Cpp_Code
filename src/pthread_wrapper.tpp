#ifndef PTHREAD_WRAPPER_TPP
#define PTHREAD_WRAPPER_TPP

#include "pthread_wrapper.h"
#include <iostream>

// invoke_helper definition
template <typename T, typename MemFn, typename Tuple, std::size_t... I>
auto invoke_helper(T* obj, MemFn memFn, Tuple&& tup, std::index_sequence<I...>)
    -> decltype((obj->*memFn)(std::get<I>(std::forward<Tuple>(tup))...))
{
    return (obj->*memFn)(std::get<I>(std::forward<Tuple>(tup))...);
}

// invoke definition
template <typename T, typename MemFn, typename Tuple>
auto invoke(T* obj, MemFn memFn, Tuple&& tup)
    -> decltype(invoke_helper(obj, memFn, std::forward<Tuple>(tup),
                              std::make_index_sequence<std::tuple_size<std::decay_t<Tuple>>::value>{}))
{
    return invoke_helper(obj, memFn, std::forward<Tuple>(tup),
                         std::make_index_sequence<std::tuple_size<std::decay_t<Tuple>>::value>{});
}

// ThreadCall constructor
template <typename T, typename MemFn, typename... Args>
ThreadCall<T, MemFn, Args...>::ThreadCall(T* o, MemFn mf, Args&&... a)
    : obj(o), memFn(mf), args(std::forward<Args>(a)...)
{}

// pthread entry point
template <typename T, typename MemFn, typename... Args>
void* thread_entry(void* arg)
{
    auto* call = static_cast<ThreadCall<T, MemFn, Args...>*>(arg);
    if (!call) return nullptr;
    try {
        invoke(call->obj, call->memFn, call->args);
    } catch (const std::exception& e) {
        std::cerr << "Exception in pthread thread: " << e.what() << "\n";
    } catch (...) {
        std::cerr << "Unknown exception in pthread thread\n";
    }
    delete call;
    return nullptr;
}

// pthread_create_member implementation
template <typename T, typename MemFn, typename... Args>
int pthread_create_member(pthread_t* thread, T* obj, MemFn memFn, Args&&... args)
{
    using CallType = ThreadCall<T, MemFn, Args...>;

    auto* call = new CallType(obj, memFn, std::forward<Args>(args)...);

    // Cast the lambda to a function pointer compatible with pthread
    void* (*entry)(void*) = +[](void* arg) -> void* {
        auto* c = static_cast<CallType*>(arg);
        invoke(c->obj, c->memFn, c->args);
        delete c;
        return nullptr;
    };

    return pthread_create(thread, nullptr, entry, call);
}

#endif // PTHREAD_WRAPPER_TPP
