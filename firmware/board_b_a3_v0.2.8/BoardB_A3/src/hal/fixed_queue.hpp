#pragma once
#include <array>
#include <cstddef>
namespace a3 {
template<class T,std::size_t N> class FixedQueue {
    std::array<T,N> a{};std::size_t head=0,used=0;
public:
    bool empty()const{return !used;}
    std::size_t size()const{return used;}
    constexpr std::size_t capacity()const{return N;}
    const T& front()const{return a[head];}
    void pop_front(){if(used){head=(head+1)%N;--used;}}
    bool push_back(T const& v){if(used==N)return false;a[(head+used)%N]=v;++used;return true;}
    void clear(){head=used=0;}
};
template<class T,std::size_t N> class FixedLog {
    std::array<T,N> a{};std::size_t used=0;
public:
    std::size_t size()const{return used;}
    constexpr std::size_t capacity()const{return N;}
    bool push_back(T const& v){if(used==N)return false;a[used++]=v;return true;}
    const T* begin()const{return a.data();}
    const T* end()const{return a.data()+used;}
    void clear(){used=0;}
};
}
