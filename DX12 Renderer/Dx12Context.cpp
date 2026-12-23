#include "Dx12Context.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

#pragma comment(lib, "d3d12.lib")
#pragma comment(lib, "dxgi.lib")

using Microsoft::WRL::ComPtr;

static constexpr size_t kUploadPageSize = 1024 * 1024;

void ThrowIfFailed(HRESULT hr, const char* what)
{
	if (SUCCEEDED(hr)) return;
	char code[32];
	std::snprintf(code, sizeof(code), " (0x%08X)", (unsigned)hr);
	throw std::runtime_error(std::string(what) + code);
}

#ifdef _DEBUG
static void CALLBACK OnDebugMessage(D3D12_MESSAGE_CATEGORY, D3D12_MESSAGE_SEVERITY severity,
	D3D12_MESSAGE_ID, LPCSTR description, void*)
{
	if (severity <= D3D12_MESSAGE_SEVERITY_WARNING)
		std::fprintf(stderr, "[d3d12] %s\n", description);
}
#endif

void Dx12Context::CreateDevice(IDXGIFactory6* factory)
{
	// Fastest GPU first
	ComPtr<IDXGIAdapter1> adapter;
	for (UINT i = 0; factory->EnumAdapterByGpuPreference(i, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE,
		IID_PPV_ARGS(adapter.ReleaseAndGetAddressOf())) != DXGI_ERROR_NOT_FOUND; ++i) {
		DXGI_ADAPTER_DESC1 desc;
		adapter->GetDesc1(&desc);
		if (desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) continue;
		if (SUCCEEDED(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_11_0, IID_PPV_ARGS(&m_device)))) return;
	}

	// No usable GPU: software rendering
	ThrowIfFailed(factory->EnumWarpAdapter(IID_PPV_ARGS(adapter.ReleaseAndGetAddressOf())), "EnumWarpAdapter");
	ThrowIfFailed(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_11_0, IID_PPV_ARGS(&m_device)), "D3D12CreateDevice");
}

void Dx12Context::Init(HWND window, int width, int height)
{
#ifdef _DEBUG
	// Needs the "Graphics Tools" optional Windows feature
	ComPtr<ID3D12Debug> debug;
	if (SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(&debug)))) debug->EnableDebugLayer();
	else std::fprintf(stderr, "[d3d12] debug layer not available\n");
#endif

	ComPtr<IDXGIFactory6> factory;
	ThrowIfFailed(CreateDXGIFactory2(0, IID_PPV_ARGS(&factory)), "CreateDXGIFactory2");
	CreateDevice(factory.Get());

#ifdef _DEBUG
	ComPtr<ID3D12InfoQueue1> infoQueue;
	if (SUCCEEDED(m_device.As(&infoQueue))) {
		DWORD cookie = 0;
		infoQueue->RegisterMessageCallback(OnDebugMessage, D3D12_MESSAGE_CALLBACK_FLAG_NONE, nullptr, &cookie);
	}
#endif

	D3D12_COMMAND_QUEUE_DESC queueDesc = {};
	queueDesc.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
	ThrowIfFailed(m_device->CreateCommandQueue(&queueDesc, IID_PPV_ARGS(&m_queue)), "CreateCommandQueue");

	m_width = std::max(width, 1);
	m_height = std::max(height, 1);
	DXGI_SWAP_CHAIN_DESC1 swapDesc = {};
	swapDesc.Width = (UINT)m_width;
	swapDesc.Height = (UINT)m_height;
	swapDesc.Format = kFormat;
	swapDesc.SampleDesc.Count = 1;
	swapDesc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
	swapDesc.BufferCount = kFrameCount;
	swapDesc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
	ComPtr<IDXGISwapChain1> swapChain;
	ThrowIfFailed(factory->CreateSwapChainForHwnd(m_queue.Get(), window, &swapDesc, nullptr, nullptr, &swapChain), "CreateSwapChainForHwnd");
	ThrowIfFailed(factory->MakeWindowAssociation(window, DXGI_MWA_NO_ALT_ENTER), "MakeWindowAssociation");
	ThrowIfFailed(swapChain.As(&m_swapChain), "IDXGISwapChain3");

	D3D12_DESCRIPTOR_HEAP_DESC heapDesc = {};
	heapDesc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV;
	heapDesc.NumDescriptors = kFrameCount;
	ThrowIfFailed(m_device->CreateDescriptorHeap(&heapDesc, IID_PPV_ARGS(&m_rtvHeap)), "CreateDescriptorHeap (RTV)");
	heapDesc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
	heapDesc.NumDescriptors = kSrvCount;
	heapDesc.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
	ThrowIfFailed(m_device->CreateDescriptorHeap(&heapDesc, IID_PPV_ARGS(&m_srvHeap)), "CreateDescriptorHeap (SRV)");
	m_rtvStep = m_device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV);
	m_srvStep = m_device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);
	m_freeSrvs.clear();
	for (UINT i = kSrvCount; i > 0; --i) m_freeSrvs.push_back(i - 1);

	for (Frame& f : m_frames)
		ThrowIfFailed(m_device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&f.allocator)), "CreateCommandAllocator");
	ThrowIfFailed(m_device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, m_frames[0].allocator.Get(), nullptr, IID_PPV_ARGS(&m_list)), "CreateCommandList");
	ThrowIfFailed(m_list->Close(), "Close command list");

	ThrowIfFailed(m_device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&m_fence)), "CreateFence");
	m_fenceEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
	if (!m_fenceEvent) ThrowIfFailed(HRESULT_FROM_WIN32(GetLastError()), "CreateEvent");

	CreateBackBufferViews();
}

void Dx12Context::Shutdown()
{
	if (m_queue && m_fence && m_fenceEvent) {
		try { WaitIdle(); }
		catch (const std::exception&) {}   // device lost: nothing left to wait for
	}
	if (m_fenceEvent) CloseHandle(m_fenceEvent);
	m_fenceEvent = nullptr;

	for (Frame& f : m_frames) f = Frame();
	m_list.Reset();
	m_fence.Reset();
	m_srvHeap.Reset();
	m_rtvHeap.Reset();
	m_swapChain.Reset();
	m_queue.Reset();
	m_device.Reset();
}

void Dx12Context::CreateBackBufferViews()
{
	D3D12_CPU_DESCRIPTOR_HANDLE rtv = m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
	for (UINT i = 0; i < kFrameCount; ++i) {
		ThrowIfFailed(m_swapChain->GetBuffer(i, IID_PPV_ARGS(m_frames[i].backBuffer.ReleaseAndGetAddressOf())), "GetBuffer");
		m_device->CreateRenderTargetView(m_frames[i].backBuffer.Get(), nullptr, rtv);
		rtv.ptr += m_rtvStep;
	}
	m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
}

void Dx12Context::Resize(int width, int height)
{
	// Every reference to the back buffers must be gone before ResizeBuffers
	WaitIdle();
	for (Frame& f : m_frames) f.backBuffer.Reset();
	ThrowIfFailed(m_swapChain->ResizeBuffers(kFrameCount, (UINT)width, (UINT)height, kFormat, 0), "ResizeBuffers");
	m_width = width;
	m_height = height;
	CreateBackBufferViews();
}

void Dx12Context::WaitForFence(UINT64 value)
{
	if (m_fence->GetCompletedValue() >= value) return;
	ThrowIfFailed(m_fence->SetEventOnCompletion(value, m_fenceEvent), "SetEventOnCompletion");
	WaitForSingleObject(m_fenceEvent, INFINITE);
}

void Dx12Context::WaitIdle()
{
	ThrowIfFailed(m_queue->Signal(m_fence.Get(), ++m_lastFenceValue), "Signal");
	WaitForFence(m_lastFenceValue);
}

void Dx12Context::Transition(D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after)
{
	D3D12_RESOURCE_BARRIER barrier = {};
	barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
	barrier.Transition.pResource = m_frames[m_frameIndex].backBuffer.Get();
	barrier.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
	barrier.Transition.StateBefore = before;
	barrier.Transition.StateAfter = after;
	m_list->ResourceBarrier(1, &barrier);
}

D3D12_CPU_DESCRIPTOR_HANDLE Dx12Context::CurrentRtv() const
{
	D3D12_CPU_DESCRIPTOR_HANDLE rtv = m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
	rtv.ptr += (SIZE_T)m_frameIndex * m_rtvStep;
	return rtv;
}

void Dx12Context::BeginFrame(int width, int height)
{
	if (width > 0 && height > 0 && (width != m_width || height != m_height)) Resize(width, height);

	// The GPU may still be using this frame's allocator and vertices
	Frame& f = m_frames[m_frameIndex];
	WaitForFence(f.fenceValue);
	for (UploadPage& p : f.pages) p.used = 0;

	ThrowIfFailed(f.allocator->Reset(), "Reset command allocator");
	ThrowIfFailed(m_list->Reset(f.allocator.Get(), nullptr), "Reset command list");

	Transition(D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_RENDER_TARGET);
	D3D12_CPU_DESCRIPTOR_HANDLE rtv = CurrentRtv();
	m_list->OMSetRenderTargets(1, &rtv, FALSE, nullptr);
}

void Dx12Context::EndFrame()
{
	Transition(D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PRESENT);
	ThrowIfFailed(m_list->Close(), "Close command list");
	ID3D12CommandList* lists[] = { m_list.Get() };
	m_queue->ExecuteCommandLists(1, lists);

	HRESULT hr = m_swapChain->Present(1, 0);
	if (hr == DXGI_ERROR_DEVICE_REMOVED) hr = m_device->GetDeviceRemovedReason();
	ThrowIfFailed(hr, "Present");

	ThrowIfFailed(m_queue->Signal(m_fence.Get(), ++m_lastFenceValue), "Signal");
	m_frames[m_frameIndex].fenceValue = m_lastFenceValue;
	m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
}

D3D12_GPU_VIRTUAL_ADDRESS Dx12Context::Upload(const void* data, size_t size)
{
	std::vector<UploadPage>& pages = m_frames[m_frameIndex].pages;
	auto it = std::find_if(pages.begin(), pages.end(), [&](const UploadPage& p) { return p.size - p.used >= size; });

	if (it == pages.end()) {
		UploadPage page;
		page.size = std::max(size, kUploadPageSize);

		D3D12_HEAP_PROPERTIES heap = {};
		heap.Type = D3D12_HEAP_TYPE_UPLOAD;
		D3D12_RESOURCE_DESC desc = {};
		desc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
		desc.Width = page.size;
		desc.Height = 1;
		desc.DepthOrArraySize = 1;
		desc.MipLevels = 1;
		desc.SampleDesc.Count = 1;
		desc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
		ThrowIfFailed(m_device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc,
			D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(&page.buffer)), "Create upload buffer");

		D3D12_RANGE noRead = { 0, 0 };
		ThrowIfFailed(page.buffer->Map(0, &noRead, reinterpret_cast<void**>(&page.mapped)), "Map upload buffer");
		pages.push_back(std::move(page));
		it = pages.end() - 1;
	}

	std::memcpy(it->mapped + it->used, data, size);
	D3D12_GPU_VIRTUAL_ADDRESS address = it->buffer->GetGPUVirtualAddress() + it->used;
	it->used = std::min(it->size, (it->used + size + 15) & ~(size_t)15);
	return address;
}

void Dx12Context::AllocateSrv(D3D12_CPU_DESCRIPTOR_HANDLE* cpu, D3D12_GPU_DESCRIPTOR_HANDLE* gpu)
{
	if (m_freeSrvs.empty()) throw std::runtime_error("SRV heap is full");
	UINT index = m_freeSrvs.back();
	m_freeSrvs.pop_back();
	cpu->ptr = m_srvHeap->GetCPUDescriptorHandleForHeapStart().ptr + (SIZE_T)index * m_srvStep;
	gpu->ptr = m_srvHeap->GetGPUDescriptorHandleForHeapStart().ptr + (UINT64)index * m_srvStep;
}

void Dx12Context::FreeSrv(D3D12_CPU_DESCRIPTOR_HANDLE cpu)
{
	m_freeSrvs.push_back((UINT)((cpu.ptr - m_srvHeap->GetCPUDescriptorHandleForHeapStart().ptr) / m_srvStep));
}
