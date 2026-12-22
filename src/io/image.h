#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "types.h"

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

namespace aether {

inline auto reflect_index( int i, int n ) -> int
{
	if ( n <= 1 )
		return 0;
	while ( i < 0 || i >= n ) {
		if ( i < 0 )
			i = -i;
		if ( i >= n )
			i = 2 * n - 2 - i;
	}
	return i;
}

inline auto gaussian_kernel( double sigma ) -> std::vector< float >
{
	auto r = std::max( 1, ( int )std::ceil( 3.0 * sigma ) );
	std::vector< float > k( 2 * r + 1 );
	double sum = 0.0;
	for ( int i = -r; i <= r; ++i ) {
		auto v = std::exp( -( i * i ) / ( 2.0 * sigma * sigma ) );
		k[ i + r ] = ( float )v;
		sum += v;
	}
	for ( auto& v : k )
		v /= ( float )sum;
	return k;
}

inline auto blur_1d( std::vector< float >& line, const std::vector< float >& kernel, int n ) -> void
{
	std::vector< float > out( n );
	auto r = ( int )kernel.size( ) / 2;
	for ( int i = 0; i < n; ++i ) {
		float sum = 0.f;
		for ( int k = -r; k <= r; ++k )
			sum += line[ reflect_index( i + k, n ) ] * kernel[ k + r ];
		out[ i ] = sum;
	}
	line.swap( out );
}

inline auto resize_image( const image& img, int target_w, int target_h ) -> image;

inline auto load_image( const std::string& path, int target_w = 0, int target_h = 0 ) -> image
{
	if ( !std::filesystem::exists( path ) )
		throw std::runtime_error( "Image not found at " + path );
	int w = 0, h = 0, c = 0;
	unsigned char* raw = stbi_load( path.c_str( ), &w, &h, &c, 3 );
	if ( !raw )
		throw std::runtime_error( "Cannot decode image: " + path );
	image img( w, h, 3 );
	auto n = ( size_t )w * h * 3;
	for ( size_t i = 0; i < n; ++i )
		img.data[ i ] = raw[ i ] / 255.f;
	stbi_image_free( raw );
	if ( target_w > 0 && target_h > 0 && ( target_w != w || target_h != h ) )
		img = resize_image( img, target_w, target_h );
	return img;
}

inline auto save_png( const std::string& path, int width, int height, const uint8_t* pixels, int channels ) -> void
{
	std::filesystem::path p( path );
	if ( p.has_parent_path( ) )
		std::filesystem::create_directories( p.parent_path( ) );
	if ( !stbi_write_png( path.c_str( ), width, height, channels, pixels, width * channels ) )
		throw std::runtime_error( "Cannot write PNG: " + path );
}

inline auto save_image( const std::string& path, const image& img ) -> void
{
	std::filesystem::path p( path );
	if ( p.has_parent_path( ) )
		std::filesystem::create_directories( p.parent_path( ) );
	auto c = img.channels == 1 ? 1 : 3;
	std::vector< uint8_t > buf( img.pixel_count( ) * ( size_t )c );
	for ( size_t i = 0; i < buf.size( ); ++i )
		buf[ i ] = ( uint8_t )std::lround( std::clamp( img.data[ i ], 0.0f, 1.0f ) * 255.0f );
	if ( c == 1 ) {
		if ( !stbi_write_png( path.c_str( ), img.width, img.height, 1, buf.data( ), img.width ) )
			throw std::runtime_error( "Cannot write image: " + path );
	}
	else
		save_png( path, img.width, img.height, buf.data( ), 3 );
}

inline auto resize_image( const image& img, int target_w, int target_h ) -> image
{
	target_w = std::max( 1, target_w );
	target_h = std::max( 1, target_h );
	image out( target_w, target_h, img.channels );
	auto sx = ( double )img.width / target_w;
	auto sy = ( double )img.height / target_h;
	for ( int y = 0; y < target_h; ++y ) {
		auto src_y = ( y + 0.5 ) * sy - 0.5;
		auto y0 = ( int )std::floor( src_y );
		auto fy = src_y - y0;
		auto ya = std::clamp( y0, 0, img.height - 1 );
		auto yb = std::clamp( y0 + 1, 0, img.height - 1 );
		for ( int x = 0; x < target_w; ++x ) {
			auto src_x = ( x + 0.5 ) * sx - 0.5;
			auto x0 = ( int )std::floor( src_x );
			auto fx = src_x - x0;
			auto xa = std::clamp( x0, 0, img.width - 1 );
			auto xb = std::clamp( x0 + 1, 0, img.width - 1 );
			for ( int c = 0; c < img.channels; ++c ) {
				auto v = img.at( ya, xa, c ) * ( 1 - fx ) * ( 1 - fy ) +
						 img.at( ya, xb, c ) * fx * ( 1 - fy ) +
						 img.at( yb, xa, c ) * ( 1 - fx ) * fy +
						 img.at( yb, xb, c ) * fx * fy;
				out.at( y, x, c ) = ( float )std::clamp( v, 0.0, 1.0 );
			}
		}
	}
	return out;
}

inline auto to_grayscale( const image& rgb ) -> image
{
	if ( rgb.channels == 1 )
		return rgb;
	image g( rgb.width, rgb.height, 1 );
	for ( size_t i = 0; i < rgb.pixel_count( ); ++i )
		g.data[ i ] = 0.2989f * rgb.data[ 3 * i ] + 0.5870f * rgb.data[ 3 * i + 1 ] + 0.1140f * rgb.data[ 3 * i + 2 ];
	return g;
}

inline auto gaussian_filter( const image& img, double sigma ) -> image
{
	if ( sigma <= 0.0 )
		return img;
	auto kernel = gaussian_kernel( sigma );
	auto out = img;
	for ( int c = 0; c < img.channels; ++c ) {
		for ( int y = 0; y < img.height; ++y ) {
			std::vector< float > line( img.width );
			for ( int x = 0; x < img.width; ++x )
				line[ x ] = out.at( y, x, c );
			blur_1d( line, kernel, img.width );
			for ( int x = 0; x < img.width; ++x )
				out.at( y, x, c ) = line[ x ];
		}
		for ( int x = 0; x < img.width; ++x ) {
			std::vector< float > line( img.height );
			for ( int y = 0; y < img.height; ++y )
				line[ y ] = out.at( y, x, c );
			blur_1d( line, kernel, img.height );
			for ( int y = 0; y < img.height; ++y )
				out.at( y, x, c ) = line[ y ];
		}
	}
	return out;
}

inline auto median_filter( const image& img, int size ) -> image
{
	auto r = std::max( 1, size ) / 2;
	image out( img.width, img.height, img.channels );
	std::vector< float > window;
	window.reserve( ( size_t )size * size );
	for ( int c = 0; c < img.channels; ++c ) {
		for ( int y = 0; y < img.height; ++y ) {
			for ( int x = 0; x < img.width; ++x ) {
				window.clear( );
				for ( int dy = -r; dy <= r; ++dy ) {
					auto yy = std::clamp( y + dy, 0, img.height - 1 );
					for ( int dx = -r; dx <= r; ++dx ) {
						auto xx = std::clamp( x + dx, 0, img.width - 1 );
						window.push_back( img.at( yy, xx, c ) );
					}
				}
				auto mid = window.size( ) / 2;
				std::nth_element( window.begin( ), window.begin( ) + mid, window.end( ) );
				out.at( y, x, c ) = window[ mid ];
			}
		}
	}
	return out;
}

inline auto lerp_arrays( const std::vector< float >& a, const std::vector< float >& b, float t ) -> std::vector< float >
{
	std::vector< float > out( a.size( ) );
	for ( size_t i = 0; i < a.size( ); ++i )
		out[ i ] = a[ i ] + ( b[ i ] - a[ i ] ) * t;
	return out;
}

inline auto percentile( std::vector< float > values, double p ) -> double
{
	if ( values.empty( ) )
		return 0.0;
	std::sort( values.begin( ), values.end( ) );
	auto rank = ( p / 100.0 ) * ( double )( values.size( ) - 1 );
	auto lo = ( size_t )std::floor( rank );
	auto hi = std::min( values.size( ) - 1, lo + 1 );
	auto t = rank - ( double )lo;
	return values[ lo ] * ( 1.0 - t ) + values[ hi ] * t;
}

inline auto sample_bilinear( const image& img, double x, double y, int c = 0 ) -> float
{
	x = std::clamp( x, 0.0, ( double )img.width - 1.0 );
	y = std::clamp( y, 0.0, ( double )img.height - 1.0 );
	auto x0 = ( int )std::floor( x );
	auto y0 = ( int )std::floor( y );
	auto x1 = std::min( x0 + 1, img.width - 1 );
	auto y1 = std::min( y0 + 1, img.height - 1 );
	auto fx = x - x0;
	auto fy = y - y0;
	auto v = img.at( y0, x0, c ) * ( 1 - fx ) * ( 1 - fy ) +
			 img.at( y0, x1, c ) * fx * ( 1 - fy ) +
			 img.at( y1, x0, c ) * ( 1 - fx ) * fy +
			 img.at( y1, x1, c ) * fx * fy;
	return ( float )v;
}

inline auto filter_stars( const image& rgb, double threshold = 0.90, int filter_size = 5 ) -> std::pair< image, std::vector< uint8_t > >
{
	auto gray = to_grayscale( rgb );
	auto smooth = median_filter( gray, filter_size );
	auto cleaned = rgb;
	std::vector< uint8_t > mask( rgb.pixel_count( ), 0 );
	auto thresh = 1.0 - threshold;
	for ( size_t i = 0; i < rgb.pixel_count( ); ++i ) {
		float diff = gray.data[ i ] - smooth.data[ i ];
		if ( diff > thresh && gray.data[ i ] > 0.5f )
			mask[ i ] = 1;
	}
	for ( int c = 0; c < rgb.channels; ++c ) {
		image ch( rgb.width, rgb.height, 1 );
		for ( size_t i = 0; i < rgb.pixel_count( ); ++i )
			ch.data[ i ] = rgb.data[ i * rgb.channels + c ];
		auto ch_smooth = median_filter( ch, filter_size );
		for ( size_t i = 0; i < rgb.pixel_count( ); ++i ) {
			if ( mask[ i ] )
				cleaned.data[ i * rgb.channels + c ] = ch_smooth.data[ i ];
		}
	}
	return { cleaned, mask };
}

}  // namespace aether
