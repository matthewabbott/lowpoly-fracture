// SPDX-License-Identifier: MIT
// lpk_check.hpp: the kernel subset's check build (lpk.h, LPK_CHECK; C++20, compile only, never linked or run). The
// four integer types become classes that have the subset's operators and lack the forbidden ones: no 64-bit multiply,
// no division or remainder, no signed right shift, no unsigned negation; conversions that C makes silently and that
// lose nothing (a 32-bit value widened, an unsigned 32-bit value into a signed 64-bit one) stay implicit, every other
// one needs the cast C's -Wconversion -Wsign-conversion already asks for. The primitives (lpkMulWide, lpkAsr32,
// lpkAsr64) are the only way to the forbidden operations, as in the C build.
#ifndef LPK_CHECK_HPP
#define LPK_CHECK_HPP

namespace lpkc
{
template <class R> struct Int
{
	R v;
	Int() = default;
	constexpr Int( int x ) : v( (R)x ) {}
	constexpr Int( unsigned x ) : v( (R)x ) {}
	constexpr Int( long long x ) : v( (R)x ) {}
	constexpr Int( unsigned long long x ) : v( (R)x ) {}
	static constexpr bool isSigned = (R)-1 < 0;
	static constexpr bool isWide = sizeof( R ) == 8;
	// implicit only where nothing is lost: wider, and not from signed to unsigned
	template <class S>
	explicit( !( sizeof( S ) < sizeof( R ) && ( !Int<S>::isSigned || isSigned ) ) ) constexpr Int( Int<S> o )
		: v( (R)o.v )
	{
	}

	friend Int operator+( Int a, Int b ) { return Int( (R)( a.v + b.v ) ); }
	friend Int operator-( Int a, Int b ) { return Int( (R)( a.v - b.v ) ); }
	friend Int operator&( Int a, Int b ) { return Int( (R)( a.v & b.v ) ); }
	friend Int operator|( Int a, Int b ) { return Int( (R)( a.v | b.v ) ); }
	friend Int operator^( Int a, Int b ) { return Int( (R)( a.v ^ b.v ) ); }
	friend Int operator~( Int a ) { return Int( (R)~a.v ); }
	friend bool operator==( Int a, Int b ) { return a.v == b.v; }
	friend bool operator!=( Int a, Int b ) { return a.v != b.v; }
	friend bool operator<( Int a, Int b ) { return a.v < b.v; }
	friend bool operator<=( Int a, Int b ) { return a.v <= b.v; }
	friend bool operator>( Int a, Int b ) { return a.v > b.v; }
	friend bool operator>=( Int a, Int b ) { return a.v >= b.v; }
	Int& operator+=( Int b ) { return *this = *this + b; }
	Int& operator-=( Int b ) { return *this = *this - b; }
	Int& operator++() { return *this = *this + Int( 1 ); }
	Int& operator--() { return *this = *this - Int( 1 ); }

	// a 32 x 32 -> 32 product (an overflow is UB, as in C): 64-bit products only through lpkMulWide
	friend Int operator*( Int a, Int b )
		requires( !isWide )
	{
		return Int( (R)( a.v * b.v ) );
	}
	friend Int operator-( Int a )
		requires( isSigned )
	{
		return Int( (R)-a.v );
	}
};

using I32 = Int<int>;
using U32 = Int<unsigned>;
using I64 = Int<long long>;
using U64 = Int<unsigned long long>;

template <class T> constexpr bool isInt = false;
template <class R> constexpr bool isInt<Int<R>> = true;
template <class K> constexpr int countOf( K k )
{
	if constexpr ( isInt<K> )
	{
		return (int)k.v;
	}
	else
	{
		return (int)k;
	}
}

// Shifts: left on any type (a negative value's is UB in C, which UBSan finds), right on unsigned types only
template <class R, class K> Int<R> operator<<( Int<R> a, K k ) { return Int<R>( (R)( a.v << countOf( k ) ) ); }
template <class K>
	requires( isInt<K> )
I32 operator<<( int a, K k )
{
	return I32( a << countOf( k ) );
}
template <class K>
	requires( isInt<K> )
U32 operator<<( unsigned a, K k )
{
	return U32( a << countOf( k ) );
}
template <class R, class K>
	requires( !Int<R>::isSigned )
Int<R> operator>>( Int<R> a, K k )
{
	return Int<R>( (R)( a.v >> countOf( k ) ) );
}

// A buffer or a fixed array: indexed by the subset's integers
template <class T> struct Ptr
{
	T* p;
	T& operator[]( U32 i ) const { return p[i.v]; }
	T& operator[]( I32 i ) const { return p[i.v]; }
	T& operator[]( unsigned i ) const { return p[i]; }
};
template <class T, int N> struct Array
{
	T a[N];
	T& operator[]( U32 i ) { return a[i.v]; }
	T& operator[]( I32 i ) { return a[i.v]; }
	const T& operator[]( U32 i ) const { return a[i.v]; }
	const T& operator[]( I32 i ) const { return a[i.v]; }
	T& operator[]( unsigned i ) { return a[i]; }
};
} // namespace lpkc

typedef lpkc::I32 int32_t;
typedef lpkc::U32 uint32_t;
typedef lpkc::I64 int64_t;
typedef lpkc::U64 uint64_t;

static inline int64_t lpkMulWide( int32_t a, int32_t b )
{
	return int64_t( (long long)a.v * (long long)b.v );
}

static inline int32_t lpkAsr32( int32_t x, int32_t k )
{
	return int32_t( x.v >> k.v );
}

static inline int64_t lpkAsr64( int64_t x, int32_t k )
{
	return int64_t( x.v >> k.v );
}

#endif
