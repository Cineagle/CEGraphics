export module Cgr.Meta;
export import std;


export namespace Cgr
{
    template <typename T, typename U>
    concept ForwardedAs =
        std::same_as<std::remove_cvref_t<T>, U>;
}