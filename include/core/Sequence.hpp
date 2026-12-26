#pragma once

#include <cstddef>
#include <utility>
#include "DynamicArray.hpp"
#include "Exceptions.hpp"
#include "UnqPtr.hpp"

template <typename T>
class Sequence {
public:
    virtual ~Sequence() = default;

    virtual T Get(int index) const = 0;
    virtual T GetFirst() const = 0;
    virtual T GetLast() const = 0;
    virtual UnqPtr<Sequence<T>> GetSubsequence(int startIndex, int endIndex) const = 0;
    virtual int GetLength() const = 0;

    virtual void Append(T item) = 0;
    virtual void Prepend(T item) = 0;
    virtual void InsertAt(int index, T item) = 0;
    virtual void Remove(T item) = 0;
};

template <typename T>
class ArraySequence : public Sequence<T> {
private:
    DynamicArray<T> data;
    size_t count;

public:
    ArraySequence() : data(), count(0) {}

    explicit ArraySequence(size_t capacity) : data(), count(0) {
        data.reserve(capacity);
    }

    T Get(int index) const override {
        if (index < 0 || static_cast<size_t>(index) >= count) {
            throw IndexOutOfRangeException("ArraySequence::Get index out of range");
        }
        return data[static_cast<size_t>(index)];
    }

    T GetFirst() const override {
        if (count == 0) {
            throw EmptyCollectionException("ArraySequence::GetFirst on empty sequence");
        }
        return data[0];
    }

    T GetLast() const override {
        if (count == 0) {
            throw EmptyCollectionException("ArraySequence::GetLast on empty sequence");
        }
        return data[count - 1];
    }

    UnqPtr<Sequence<T>> GetSubsequence(int startIndex, int endIndex) const override {
        if (startIndex < 0 || endIndex < startIndex || static_cast<size_t>(endIndex) >= count) {
            throw IndexOutOfRangeException("ArraySequence::GetSubsequence invalid range");
        }
        auto sub = makeUnq<ArraySequence<T>>(static_cast<size_t>(endIndex - startIndex + 1));
        for (int i = startIndex; i <= endIndex; ++i) {
            sub->Append(data[static_cast<size_t>(i)]);
        }
        return sub;
    }

    int GetLength() const override {
        return static_cast<int>(count);
    }

    void Append(T item) override {
        if (count < data.size()) {
            data[count] = std::move(item);
        } else {
            data.pushBack(std::move(item));
        }
        ++count;
    }

    void Prepend(T item) override {
        InsertAt(0, std::move(item));
    }

    void InsertAt(int index, T item) override {
        if (index < 0 || static_cast<size_t>(index) > count) {
            throw IndexOutOfRangeException("ArraySequence::InsertAt index out of range");
        }
        if (count == data.size()) {
            data.pushBack(T{});
        }
        for (size_t i = count; i > static_cast<size_t>(index); --i) {
            data[i] = std::move(data[i - 1]);
        }
        data[static_cast<size_t>(index)] = std::move(item);
        ++count;
    }

    void Remove(T item) override {
        for (size_t i = 0; i < count; ++i) {
            if (data[i] == item) {
                for (size_t j = i; j + 1 < count; ++j) {
                    data[j] = std::move(data[j + 1]);
                }
                --count;
                return;
            }
        }
        throw KeyNotFoundException("ArraySequence::Remove item not found");
    }
};
