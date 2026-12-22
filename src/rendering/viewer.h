#pragma once
#include <windows.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rendering.h"

#pragma comment( lib, "user32.lib" )
#pragma comment( lib, "gdi32.lib" )

namespace aether {

struct orbit_camera {
	float yaw_deg = 0.0f;
	float pitch_deg = 0.0f;
	float distance = 400.0f;
	vec3 center{ 0, 0, 0 };
	float home_yaw = 0.0f;
	float home_pitch = 0.0f;
	float home_distance = 400.0f;

	auto to_pose( ) const -> camera_pose
	{
		auto yaw = yaw_deg * 3.14159265358979323846f / 180.0f;
		auto pitch = pitch_deg * 3.14159265358979323846f / 180.0f;
		vec3 offset{ distance * std::cos( pitch ) * std::cos( yaw ),
					 distance * std::cos( pitch ) * std::sin( yaw ),
					 distance * std::sin( pitch ) };
		return { center + offset, center, { 0, 0, 1 } };
	}

	auto reset( ) -> void
	{
		yaw_deg = home_yaw;
		pitch_deg = home_pitch;
		distance = home_distance;
	}
};

inline auto orbit_from_scene( const scene_view& view ) -> orbit_camera
{
	auto pose = default_camera( view );
	auto b = scene_bounds( view );
	orbit_camera cam;
	cam.center = { ( b[ 0 ] + b[ 1 ] ) * 0.5f, ( b[ 2 ] + b[ 3 ] ) * 0.5f, ( b[ 4 ] + b[ 5 ] ) * 0.5f };
	auto offset = pose.position - cam.center;
	cam.distance = std::sqrt( dot( offset, offset ) );
	auto dir = normalize( offset );
	cam.pitch_deg = std::asin( std::clamp( dir.z, -1.0f, 1.0f ) ) * 180.0f / 3.14159265358979323846f;
	cam.yaw_deg = std::atan2( dir.y, dir.x ) * 180.0f / 3.14159265358979323846f;
	cam.home_yaw = cam.yaw_deg;
	cam.home_pitch = cam.pitch_deg;
	cam.home_distance = cam.distance;
	return cam;
}

struct viewer_state {
	std::function< frame( const camera_pose& ) > render;
	orbit_camera cam;
	frame current;
	std::vector< uint8_t > dib;
	int width = 1024;
	int height = 768;
	bool dirty = true;
	bool dragging = false;
	int last_x = 0;
	int last_y = 0;
	int auto_close_frames = -1;
	int rendered_frames = 0;
};

inline auto viewer_to_dib( const frame& fr, std::vector< uint8_t >& dib ) -> void
{
	dib.resize( ( size_t )fr.width * fr.height * 4 );
	for ( size_t i = 0; i < ( size_t )fr.width * fr.height; ++i ) {
		dib[ i * 4 ] = fr.rgb[ i * 3 + 2 ];
		dib[ i * 4 + 1 ] = fr.rgb[ i * 3 + 1 ];
		dib[ i * 4 + 2 ] = fr.rgb[ i * 3 ];
		dib[ i * 4 + 3 ] = 255;
	}
}

inline auto viewer_wnd_proc( HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam ) -> LRESULT
{
	auto* state = ( viewer_state* )GetWindowLongPtr( hwnd, GWLP_USERDATA );
	switch ( msg ) {
		case WM_PAINT: {
			PAINTSTRUCT ps;
			auto hdc = BeginPaint( hwnd, &ps );
			if ( state && !state->dib.empty( ) ) {
				BITMAPINFO bmi{ };
				bmi.bmiHeader.biSize = sizeof( BITMAPINFOHEADER );
				bmi.bmiHeader.biWidth = state->current.width;
				bmi.bmiHeader.biHeight = -state->current.height;
				bmi.bmiHeader.biPlanes = 1;
				bmi.bmiHeader.biBitCount = 32;
				bmi.bmiHeader.biCompression = BI_RGB;
				StretchDIBits( hdc, 0, 0, state->current.width, state->current.height,
							   0, 0, state->current.width, state->current.height,
							   state->dib.data( ), &bmi, DIB_RGB_COLORS, SRCCOPY );
			}
			EndPaint( hwnd, &ps );
			return 0;
		}
		case WM_LBUTTONDOWN: {
			if ( state ) {
				state->dragging = true;
				state->last_x = ( int )( short )LOWORD( lparam );
				state->last_y = ( int )( short )HIWORD( lparam );
				SetCapture( hwnd );
			}
			return 0;
		}
		case WM_LBUTTONUP: {
			if ( state )
				state->dragging = false;
			ReleaseCapture( );
			return 0;
		}
		case WM_MOUSEMOVE: {
			if ( state && state->dragging ) {
				auto x = ( int )( short )LOWORD( lparam );
				auto y = ( int )( short )HIWORD( lparam );
				auto dx = x - state->last_x;
				auto dy = y - state->last_y;
				state->last_x = x;
				state->last_y = y;
				state->cam.yaw_deg -= ( float )dx * 0.4f;
				state->cam.pitch_deg = std::clamp( state->cam.pitch_deg + ( float )dy * 0.4f, -89.0f, 89.0f );
				state->dirty = true;
			}
			return 0;
		}
		case WM_MOUSEWHEEL: {
			if ( state ) {
				auto delta = GET_WHEEL_DELTA_WPARAM( wparam );
				if ( delta > 0 )
					state->cam.distance *= 0.88f;
				else
					state->cam.distance /= 0.88f;
				state->cam.distance = std::max( 1.0f, state->cam.distance );
				state->dirty = true;
			}
			return 0;
		}
		case WM_KEYDOWN: {
			if ( wparam == VK_ESCAPE || wparam == 'Q' )
				PostQuitMessage( 0 );
			else if ( wparam == 'R' && state ) {
				state->cam.reset( );
				state->dirty = true;
			}
			return 0;
		}
		case WM_CLOSE: {
			DestroyWindow( hwnd );
			return 0;
		}
		case WM_DESTROY: {
			PostQuitMessage( 0 );
			return 0;
		}
		default:
			return DefWindowProcW( hwnd, msg, wparam, lparam );
	}
}

inline auto run_interactive_viewer( const scene_view& view_in, const std::string& title = "Aether",
								   int auto_close_frames = -1 ) -> void
{
	auto view = view_in;
	auto state = std::make_unique< viewer_state >( );
	state->width = view.width;
	state->height = view.height;
	state->cam = orbit_from_scene( view );
	state->auto_close_frames = auto_close_frames;
	state->render = [ view ]( const camera_pose& pose ) -> frame {
		return render_scene( view, pose );
	};

	auto hinstance = GetModuleHandleW( nullptr );
	auto class_name = L"AetherViewerWindow";
	WNDCLASSW wc{ };
	wc.style = CS_HREDRAW | CS_VREDRAW;
	wc.lpfnWndProc = viewer_wnd_proc;
	wc.hInstance = hinstance;
	wc.hCursor = LoadCursor( nullptr, IDC_ARROW );
	wc.hbrBackground = ( HBRUSH )GetStockObject( BLACK_BRUSH );
	wc.lpszClassName = class_name;
	RegisterClassW( &wc );

	RECT rect{ 0, 0, state->width, state->height };
	AdjustWindowRect( &rect, WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX, FALSE );
	auto wtitle = std::wstring( title.begin( ), title.end( ) );
	auto hwnd = CreateWindowExW( 0, class_name, wtitle.c_str( ),
								 WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX,
								 CW_USEDEFAULT, CW_USEDEFAULT,
								 rect.right - rect.left, rect.bottom - rect.top,
								 nullptr, nullptr, hinstance, nullptr );
	if ( !hwnd )
		throw std::runtime_error( "Cannot create viewer window" );
	SetWindowLongPtr( hwnd, GWLP_USERDATA, ( LONG_PTR )state.get( ) );
	ShowWindow( hwnd, SW_SHOW );
	UpdateWindow( hwnd );

	bool running = true;
	while ( running ) {
		MSG msg;
		while ( PeekMessageW( &msg, nullptr, 0, 0, PM_REMOVE ) ) {
			if ( msg.message == WM_QUIT ) {
				running = false;
				break;
			}
			TranslateMessage( &msg );
			DispatchMessageW( &msg );
		}
		if ( !running )
			break;

		if ( state->dirty ) {
			state->dirty = false;
			state->current = state->render( state->cam.to_pose( ) );
			viewer_to_dib( state->current, state->dib );
			state->rendered_frames++;
			InvalidateRect( hwnd, nullptr, FALSE );
			UpdateWindow( hwnd );
			if ( state->auto_close_frames > 0 && state->rendered_frames >= state->auto_close_frames ) {
				PostQuitMessage( 0 );
				running = false;
				break;
			}
			if ( state->auto_close_frames > 0 ) {
				state->cam.yaw_deg += 15.0f;
				state->cam.pitch_deg = std::clamp( state->cam.pitch_deg + 3.0f, -89.0f, 89.0f );
				state->dirty = true;
			}
		}
		Sleep( 10 );
	}
	DestroyWindow( hwnd );
	UnregisterClassW( class_name, hinstance );
}

}  // namespace aether
