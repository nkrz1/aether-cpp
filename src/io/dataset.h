#pragma once
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "image.h"

namespace aether {

inline auto generate_synthetic_nebula( int width = 512, int height = 512, unsigned seed = 42 ) -> image
{
	std::mt19937 rng( seed );
	std::normal_distribution< float > normal( 0.0f, 1.0f );

	image rgb( width, height, 3 );
	image ring( width, height, 1 ), inner( width, height, 1 ), outer( width, height, 1 );
	image ang( width, height, 1 ), rad( width, height, 1 );

	for ( int py = 0; py < height; ++py ) {
		float y = -1.0f + 2.0f * ( float )py / ( float )( height - 1 );
		for ( int px = 0; px < width; ++px ) {
			float x = -1.0f + 2.0f * ( float )px / ( float )( width - 1 );
			float r = std::sqrt( x * x + y * y );
			ring.at( py, px ) = std::exp( -( ( r - 0.45f ) * ( r - 0.45f ) ) / 0.02f );
			inner.at( py, px ) = std::exp( -( r * r ) / 0.08f ) * 0.7f;
			outer.at( py, px ) = std::exp( -( r * r ) / 0.35f ) * 0.4f;
			rad.at( py, px ) = r;
			ang.at( py, px ) = std::atan2( y, x );
		}
	}

	image noise1( width, height, 1 ), noise2( width, height, 1 );
	for ( size_t i = 0; i < noise1.pixel_count( ); ++i ) {
		noise1.data[ i ] = normal( rng );
		noise2.data[ i ] = normal( rng );
	}
	auto turb1 = gaussian_filter( noise1, width * 0.04 );
	auto turb2 = gaussian_filter( noise2, width * 0.015 );

	for ( auto* t : { &turb1, &turb2 } ) {
		float mn = t->data[ 0 ], mx = t->data[ 0 ];
		for ( float v : t->data ) {
			mn = std::min( mn, v );
			mx = std::max( mx, v );
		}
		float span = mx - mn;
		for ( float& v : t->data )
			v = span > 1e-12f ? ( v - mn ) / span : 0.0f;
	}

	for ( int py = 0; py < height; ++py ) {
		for ( int px = 0; px < width; ++px ) {
			float ring_v = ring.at( py, px );
			float inner_v = inner.at( py, px );
			float outer_v = outer.at( py, px );
			float gas = ( ring_v * 1.2f + inner_v + outer_v ) *
						( 0.6f + 0.4f * turb1.at( py, px ) ) *
						( 0.8f + 0.2f * turb2.at( py, px ) );
			float spiral = 0.2f * std::sin( 4.0f * ang.at( py, px ) + 3.0f * rad.at( py, px ) ) *
						   std::exp( -rad.at( py, px ) );
			gas = std::max( 0.0f, gas + spiral );
			rgb.at( py, px, 0 ) = gas * 0.95f + 0.15f * ring_v;
			rgb.at( py, px, 1 ) = gas * 0.35f + 0.5f * inner_v;
			rgb.at( py, px, 2 ) = gas * 0.2f + 0.8f * inner_v;
		}
	}

	const int num_stars = 180;
	std::uniform_int_distribution< int > ix( 0, width - 1 ), iy( 0, height - 1 );
	std::uniform_real_distribution< float > bright( 0.6f, 1.0f );
	for ( int i = 0; i < num_stars; ++i ) {
		int sy = iy( rng ), sx = ix( rng );
		float sb = bright( rng );
		for ( int c = 0; c < 3; ++c )
			rgb.at( sy, sx, c ) += sb;
		for ( int dy = -1; dy <= 1; ++dy ) {
			for ( int dx = -1; dx <= 1; ++dx ) {
				int ny = sy + dy, nx = sx + dx;
				if ( ny >= 0 && ny < height && nx >= 0 && nx < width ) {
					for ( int c = 0; c < 3; ++c )
						rgb.at( ny, nx, c ) += sb * 0.25f;
				}
			}
		}
	}
	for ( float& v : rgb.data )
		v = std::clamp( v, 0.0f, 1.0f );
	return rgb;
}

inline auto download_and_extract( const std::string& url, const std::string& kaggle_name, const std::string& dest_dir ) -> void
{
	std::filesystem::create_directories( dest_dir );
	std::string filename;
	if ( !url.empty( ) ) {
		auto pos = url.find_last_of( '/' );
		filename = pos == std::string::npos ? "dataset.zip" : url.substr( pos + 1 );
	}
	else if ( !kaggle_name.empty( ) ) {
		auto pos = kaggle_name.find_last_of( '/' );
		filename = pos == std::string::npos ? "dataset.zip" : kaggle_name.substr( pos + 1 ) + ".zip";
	}
	else {
		std::cerr << "No URL or Kaggle dataset given.\n";
		return;
	}
	auto dest = std::filesystem::path( dest_dir ) / filename;
	std::string cmd = "curl -L -s -S -o \"" + dest.string( ) + "\" \"";
	if ( !url.empty( ) )
		cmd += url + "\"";
	else
		cmd += "https://www.kaggle.com/api/v1/datasets/download/" + kaggle_name + "\"";
	if ( std::system( cmd.c_str( ) ) != 0 ) {
		std::cerr << "Download failed.\n";
		return;
	}
	auto name = dest.filename( ).string( );
	if ( name.size( ) > 4 && name.substr( name.size( ) - 4 ) == ".zip" )
		std::system( ( "tar -xf \"" + dest.string( ) + "\" -C \"" + dest_dir + "\"" ).c_str( ) );
	else if ( ( name.size( ) > 7 && name.substr( name.size( ) - 7 ) == ".tar.gz" ) ||
			  ( name.size( ) > 4 && name.substr( name.size( ) - 4 ) == ".tgz" ) )
		std::system( ( "tar -xzf \"" + dest.string( ) + "\" -C \"" + dest_dir + "\"" ).c_str( ) );
}

}  // namespace aether
