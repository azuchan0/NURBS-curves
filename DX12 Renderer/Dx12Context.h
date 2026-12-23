#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <d3d12.h>
#include <dxgi1_6.h>
#include <wrl/client.h>
#include <vector>

// Throws std::runtime_error with the failing step and the HRESULT
void ThrowIfFailed(HRESULT hr, const char* what);

// Device, swap chain and per-frame resources
class Dx12Context
{
public:
	static constexpr UINT        kFrameCount = 2;
	static constexpr UINT        kSrvCount = 64;
	static constexpr DXGI_FORMAT kFormat = DXGI_FORMAT_R8G8B8A8_UNORM;

	~Dx12Context() { Shutdown(); }

	void Init(HWND window, int width, int height);
	void Shutdown();

	void BeginFrame(int width, int height);   // resizes the swap chain when needed, opens the command list
	void EndFrame();                          // submits and presents (vsync)
	void WaitIdle();

	// Copies data into memory that stays valid until the GPU is done with this frame
	D3D12_GPU_VIRTUAL_ADDRESS Upload(const void* data, size_t size);

	// Shader-visible descriptors (ImGui textures)
	void AllocateSrv(D3D12_CPU_DESCRIPTOR_HANDLE* cpu, D3D12_GPU_DESCRIPTOR_HANDLE* gpu);
	void FreeSrv(D3D12_CPU_DESCRIPTOR_HANDLE cpu);

	ID3D12Device*               Device() const      { return m_device.Get(); }
	ID3D12CommandQueue*         Queue() const       { return m_queue.Get(); }
	ID3D12GraphicsCommandList*  CommandList() const { return m_list.Get(); }
	ID3D12DescriptorHeap*       SrvHeap() const     { return m_srvHeap.Get(); }
	D3D12_CPU_DESCRIPTOR_HANDLE CurrentRtv() const;

private:
	template <class T> using ComPtr = Microsoft::WRL::ComPtr<T>;

	struct UploadPage
	{
		ComPtr<ID3D12Resource> buffer;
		unsigned char*         mapped = nullptr;
		size_t                 size = 0;
		size_t                 used = 0;
	};

	struct Frame
	{
		ComPtr<ID3D12CommandAllocator> allocator;
		ComPtr<ID3D12Resource>         backBuffer;
		std::vector<UploadPage>        pages;
		UINT64                         fenceValue = 0;
	};

	void CreateDevice(IDXGIFactory6* factory);
	void CreateBackBufferViews();
	void Resize(int width, int height);
	void WaitForFence(UINT64 value);
	void Transition(D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after);

	ComPtr<ID3D12Device>              m_device;
	ComPtr<ID3D12CommandQueue>        m_queue;
	ComPtr<IDXGISwapChain3>           m_swapChain;
	ComPtr<ID3D12DescriptorHeap>      m_rtvHeap;
	ComPtr<ID3D12DescriptorHeap>      m_srvHeap;
	ComPtr<ID3D12GraphicsCommandList> m_list;
	ComPtr<ID3D12Fence>               m_fence;
	HANDLE                            m_fenceEvent = nullptr;
	UINT64                            m_lastFenceValue = 0;

	Frame             m_frames[kFrameCount];
	UINT              m_frameIndex = 0;
	UINT              m_rtvStep = 0;
	UINT              m_srvStep = 0;
	std::vector<UINT> m_freeSrvs;
	int               m_width = 0;
	int               m_height = 0;
};
