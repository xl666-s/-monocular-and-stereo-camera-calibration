#pragma once
#include <shobjidl.h>
#include <wrl/client.h>
#include <filesystem>

inline std::filesystem::path pickPath(HWND owner,const wchar_t* title,bool folder) {
    using Microsoft::WRL::ComPtr;
    auto check=[](HRESULT result) {if (FAILED(result)) throw std::runtime_error("File dialog failed");};
    ComPtr<IFileOpenDialog> dialog;
    check(CoCreateInstance(CLSID_FileOpenDialog,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&dialog)));
    DWORD flags; check(dialog->GetOptions(&flags));
    check(dialog->SetOptions(flags|FOS_FORCEFILESYSTEM|FOS_NOCHANGEDIR|(folder?FOS_PICKFOLDERS:FOS_FILEMUSTEXIST)));
    if (!folder) {
        COMDLG_FILTERSPEC types[]={{L"相机标定参数 (*.yml, *.yaml)",L"*.yml;*.yaml"}};
        check(dialog->SetFileTypes(1,types));
    }
    check(dialog->SetTitle(title));
    HRESULT result=dialog->Show(owner);
    if (result==HRESULT_FROM_WIN32(ERROR_CANCELLED)) return {};
    check(result);
    ComPtr<IShellItem> item; check(dialog->GetResult(&item));
    PWSTR path=nullptr; check(item->GetDisplayName(SIGDN_FILESYSPATH,&path));
    std::filesystem::path resultPath(path); CoTaskMemFree(path);
    return resultPath;
}

inline std::filesystem::path pickFolder(HWND owner,const wchar_t* title=L"选择保存位置，或选择已有采集文件夹续采") {
    return pickPath(owner,title,true);
}
